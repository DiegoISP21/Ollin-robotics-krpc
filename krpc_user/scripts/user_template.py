#!/usr/bin/python3
# -*- coding:utf-8 -*-
import json
import math
import rospy
import actionlib
from actionlib_msgs.msg import GoalStatus
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from geometry_msgs.msg import PoseStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType, Navigation


class UserTemplate:

    # ------------------------------------------------------------------
    # PARAMETROS AJUSTABLES. TODOS LOS TIEMPOS ESTAN EN SEGUNDOS DE SIMULACION (reloj de ROS),
    # NO en segundos reales. Tu simulador local corre mas lento que el tiempo real.
    # ------------------------------------------------------------------
    MISSION_LIMIT_SEC = 300.0   # limite de la mision
    SAFE_MARGIN_SEC = 25.0      # si falta menos que esto, se saltan los intermedios y se va al goal
    MAX_MOVE_RETRIES = 1        # reintentos de movimiento por checkpoint
    MAX_PASS_RETRIES = 2        # reintentos de checkpoint_passed
    SETTLE_MAX_SEC = 6.0        # espera maxima a que el robot se estabilice antes de notificar
    POS_OK_M = 0.07             # error de posicion para considerar "llegue" (menor al radio Lv3 = 0.10)
    SPEED_OK = 0.03             # velocidad (m/s) para considerar "estable"
    ANG_OK_RAD = 0.07           # CAMBIO: error de orientacion (rad, ~4 grados) para notificar
    ANG_SPEED_OK = 0.03         # CAMBIO: velocidad de giro (rad/s) para considerar "quieto"

    # CAMBIO: velocidades ESTIMADAS para planear la ruta. Calibralas con tus logs
    # (distancia recorrida / tiempo de simulacion). Solo afectan el ORDEN de la ruta.
    LIN_SPEED = 0.07            # m/s PROMEDIO real por tramo (en tu log: ~1.6 m en ~25 s, con aceleracion y frenado)
    ANG_SPEED = 0.35            # rad/s (estimado)

    # CAMBIO: LLEGADA ANTICIPADA. En tu log el robot ya estaba a 0.01 m del punto pero la accion
    # tardaba ~10 s mas en dar "exito". Ahora, si ya esta dentro de estos margenes (mucho mas
    # estrictos que los de Lv3: 0.10 m y 10 grados) y casi quieto, se valida sin esperar.
    EARLY_POS_M = 0.05          # error de posicion maximo (m)
    EARLY_ANG_RAD = 0.06        # error de orientacion maximo (rad, ~3.4 grados)
    EARLY_HOLD_SEC = 1.0        # tiempo (simulacion) que debe mantenerse asi

    # Si quieres forzar un orden: [1, 6, 2, ...]. Con None se calcula solo.
    MANUAL_ROUTE = None

    def __init__(self):
        rospy.init_node('krpc_user')

        # Action client
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        # Service client
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        # Subscriber
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)  # DO NOT REMOVE THIS LINE

        # Posicion, orientacion y velocidad actuales del robot
        self.__current_position = None
        self.__current_quat = None
        self.__current_speed = None
        self.__current_ang_speed = None  # CAMBIO: velocidad de giro actual
        self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)

        # Service server
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing) # DO NOT REMOVE THIS LINE

        self.__started = False
        self.__action_active = False
        self.__stop_requested = False
        rospy.set_param('/ib2_user/ready', True) # DO NOT REMOVE THIS LINE

    def __callback_nav(self, data):
        p = data.pose.pose.position
        o = data.pose.pose.orientation
        v = data.twist.linear
        self.__current_position = [p.x, p.y, p.z]
        self.__current_quat = [o.x, o.y, o.z, o.w]
        self.__current_speed = math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2)
        w = data.twist.angular
        self.__current_ang_speed = math.sqrt(w.x ** 2 + w.y ** 2 + w.z ** 2)

    # CAMBIO: cancela una accion SOLO si sigue activa (antes daba el error "RECALLING ... DONE")
    def __cancel_if_active(self, client):
        try:
            if client.get_state() in (GoalStatus.PENDING, GoalStatus.ACTIVE):
                client.cancel_goal()
        except Exception as exc:
            rospy.logwarn('cancel_if_active: %s', exc)

    def __notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start')
        res = self.__mission_start()
        rospy.loginfo('mission_start result: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished')
        res = self.__mission_finished()
        rospy.loginfo('mission_finished result: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_checkpoint_passed(self, checkpoint_id):
        rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)
        self.__checkpoint_client.wait_for_server()
        goal = CheckpointPassedGoal()
        goal.checkpoint_id = checkpoint_id
        self.__checkpoint_client.send_goal(goal)
        deadline = rospy.get_time() + 10.0
        while not rospy.is_shutdown() and not self.__stop_requested:
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
                result = self.__checkpoint_client.get_result()
                rospy.loginfo('checkpoint_passed result: %s', result)
                return result.success
            if rospy.get_time() > deadline:
                rospy.logwarn('checkpoint_passed timeout, cancelling')
                break
        self.__cancel_if_active(self.__checkpoint_client)
        return False

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint:
                return int(checkpoint[key])
        return None

    # Lee TODOS los checkpoints que entregue el servidor (la cantidad puede variar en cada corrida)
    def __load_checkpoints(self):
        rospy.wait_for_service('/mission/get_checkpoints')
        res = self.__checkpoints()
        if not res.success:
            return [], None
        result = []
        goal_id = None
        try:
            payload = json.loads(res.message)
            goal_id = payload.get('goalpoint_id')
            raw = payload.get('checkpoints', payload.get('Checkpoints', []))
            for cp in raw:
                if not isinstance(cp, dict):
                    continue
                cp_id = self.__get_checkpoint_id(cp)
                position = cp.get('position')
                if cp_id is None or not (isinstance(position, list) and len(position) >= 3):
                    continue
                quaternion = [0.0, 0.0, 0.0, 1.0]
                attitude = cp.get('attitude')
                if isinstance(attitude, dict):
                    q = attitude.get('quaternion')
                    if isinstance(q, list) and len(q) >= 4:
                        quaternion = [float(q[0]), float(q[1]), float(q[2]), float(q[3])]
                result.append({
                    'checkpoint_id': cp_id,
                    'position': [float(position[0]), float(position[1]), float(position[2])],
                    'quaternion': quaternion,
                })
        except Exception as e:
            rospy.logwarn('Failed to parse checkpoints payload: %s', e)
            return [], None
        if goal_id is not None:
            goal_id = int(goal_id)
        return result, goal_id

    def __dist(self, a, b):
        return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)

    # Angulo (radianes) entre dos orientaciones
    def __quat_angle(self, q1, q2):
        dot = abs(q1[0] * q2[0] + q1[1] * q2[1] + q1[2] * q2[2] + q1[3] * q2[3])
        return 2.0 * math.acos(min(1.0, dot))

    # ------------------------------------------------------------------
    # CAMBIO: costo de ir de A a B = TIEMPO ESTIMADO, suponiendo que el robot gira MIENTRAS avanza.
    # Como las dos cosas pasan a la vez, el tiempo es el mayor de los dos (no la suma).
    # ------------------------------------------------------------------
    def __travel_time(self, pos_a, q_a, pos_b, q_b):
        t_lin = self.__dist(pos_a, pos_b) / self.LIN_SPEED
        t_ang = self.__quat_angle(q_a, q_b) / self.ANG_SPEED
        return max(t_lin, t_ang)

    # ------------------------------------------------------------------
    # CAMBIO: planificador EXACTO (Held-Karp) para hasta 12 checkpoints intermedios.
    # Inicio = posicion actual, final = goal. Funciona con cualquier cantidad de checkpoints al azar.
    # Con mas de 12 usa vecino mas cercano.
    # ------------------------------------------------------------------
    def __plan_route(self, checkpoints, goal_id):
        by_id = dict((cp['checkpoint_id'], cp) for cp in checkpoints)
        goal = by_id.get(goal_id)
        middle = [cp for cp in checkpoints if cp['checkpoint_id'] != goal_id]

        start_pos = self.__current_position
        start_q = self.__current_quat
        if start_pos is None:
            rospy.logwarn('Sin posicion actual todavia; uso el origen como inicio')
            start_pos = [0.0, 0.0, 0.0]
        if start_q is None:
            start_q = [0.0, 0.0, 0.0, 1.0]
        rospy.loginfo('inicio: %.3f %.3f %.3f', start_pos[0], start_pos[1], start_pos[2])

        cost = self.__travel_time
        n = len(middle)

        if self.MANUAL_ROUTE:
            order = [by_id[i] for i in self.MANUAL_ROUTE if i in by_id and i != goal_id]
            usados = set(cp['checkpoint_id'] for cp in order)
            order += [cp for cp in middle if cp['checkpoint_id'] not in usados]
        elif n == 0:
            order = []
        elif n <= 12:
            INF = float('inf')
            c0 = [cost(start_pos, start_q, m['position'], m['quaternion']) for m in middle]
            c = [[cost(a['position'], a['quaternion'], b['position'], b['quaternion']) for b in middle] for a in middle]
            if goal is not None:
                cg = [cost(a['position'], a['quaternion'], goal['position'], goal['quaternion']) for a in middle]
            else:
                cg = [0.0] * n
            size = 1 << n
            dp = [[INF] * n for _ in range(size)]
            par = [[-1] * n for _ in range(size)]
            for i in range(n):
                dp[1 << i][i] = c0[i]
            for mask in range(size):
                for j in range(n):
                    cur = dp[mask][j]
                    if cur == INF or not (mask >> j) & 1:
                        continue
                    for k in range(n):
                        if (mask >> k) & 1:
                            continue
                        nm = mask | (1 << k)
                        v = cur + c[j][k]
                        if v < dp[nm][k]:
                            dp[nm][k] = v
                            par[nm][k] = j
            full = size - 1
            last = min(range(n), key=lambda j: dp[full][j] + cg[j])
            idx = []
            mask, j = full, last
            while j != -1:
                idx.append(j)
                pj = par[mask][j]
                mask ^= (1 << j)
                j = pj
            idx.reverse()
            order = [middle[i] for i in idx]
        else:
            order, pending, prev = [], list(middle), start_pos
            while pending:
                nxt = min(pending, key=lambda cp: self.__dist(prev, cp['position']))
                order.append(nxt)
                pending.remove(nxt)
                prev = nxt['position']

        if goal is not None:
            order.append(goal)
        rospy.loginfo('RUTA: %s', [cp['checkpoint_id'] for cp in order])
        return order

    # ------------------------------------------------------------------
    # CAMBIO: movimiento con tiempo maximo calculado segun la distancia y el giro.
    # La rotacion ocurre mientras avanza porque se manda posicion + orientacion en un solo comando.
    # El tiempo maximo esta en segundos de SIMULACION (antes se agotaba en tiempo real).
    # ------------------------------------------------------------------
    def __move_to_checkpoint(self, cp):
        position = cp['position']
        quaternion = cp['quaternion']

        origen = self.__current_position
        q0 = self.__current_quat or [0.0, 0.0, 0.0, 1.0]
        if origen is not None:
            esperado = self.__travel_time(origen, q0, position, quaternion)
        else:
            esperado = 30.0
        timeout = min(150.0, max(40.0, esperado * 3.0 + 15.0))
        rospy.loginfo('moving to CP%d (%.2f %.2f %.2f). tiempo estimado %.0fs, limite %.0fs',
                      cp['checkpoint_id'], position[0], position[1], position[2], esperado, timeout)

        target = PoseStamped()
        target.header.frame_id = 'iss_body'
        target.pose.position.x = position[0]
        target.pose.position.y = position[1]
        target.pose.position.z = position[2]
        target.pose.orientation.x = quaternion[0]
        target.pose.orientation.y = quaternion[1]
        target.pose.orientation.z = quaternion[2]
        target.pose.orientation.w = quaternion[3]

        command_type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)
        goal = CtlCommandGoal(target=target, type=command_type)
        self.__action_active = True
        try:
            self.__command.wait_for_server(rospy.Duration(5.0))
            self.__command.send_goal(goal)
            t_ini = rospy.get_time()
            ultimo_log = t_ini
            estable_desde = None
            while not rospy.is_shutdown() and not self.__stop_requested:
                if self.__command.wait_for_result(rospy.Duration(0.2)):
                    result = self.__command.get_result()
                    rospy.loginfo('move result type=%s (0 = exito)', result.type)
                    return result.type == CtlCommandResult.TERMINATE_SUCCESS
                ahora = rospy.get_time()
                # CAMBIO: log de progreso cada 5 s de simulacion para ver si realmente avanza
                if ahora - ultimo_log >= 5.0 and self.__current_position is not None:
                    rospy.loginfo('  progreso CP%d: faltan %.2f m, vel %.3f m/s, t=%.0fs',
                                  cp['checkpoint_id'], self.__dist(self.__current_position, position),
                                  self.__current_speed or 0.0, ahora - t_ini)
                    ultimo_log = ahora
                # CAMBIO: si ya llego bien (posicion + orientacion) y esta quieto, no esperamos a la accion
                if (self.__current_position is not None and self.__current_quat is not None
                        and self.__current_speed is not None):
                    err_p = self.__dist(self.__current_position, position)
                    err_a = self.__quat_angle(self.__current_quat, quaternion)
                    if (err_p < self.EARLY_POS_M and err_a < self.EARLY_ANG_RAD
                            and self.__current_speed < self.SPEED_OK
                            and (self.__current_ang_speed or 0.0) < self.ANG_SPEED_OK):
                        if estable_desde is None:
                            estable_desde = ahora
                        elif ahora - estable_desde >= self.EARLY_HOLD_SEC:
                            rospy.loginfo('llegada anticipada a CP%d (err %.3f m, %.1f deg) t=%.0fs',
                                          cp['checkpoint_id'], err_p, math.degrees(err_a), ahora - t_ini)
                            return True
                    else:
                        estable_desde = None
                if ahora - t_ini > timeout:
                    rospy.logwarn('tiempo agotado hacia CP%d', cp['checkpoint_id'])
                    break
            self.__cancel_if_active(self.__command)
            self.__command.wait_for_result(rospy.Duration(3.0))
            return False
        finally:
            self.__action_active = False

    # CAMBIO: antes de notificar espera a que el robot este en posicion, ORIENTADO y quieto.
    # (la version anterior solo revisaba la posicion, y un checkpoint puede salir NG por orientacion)
    # Ademas deja en el log los errores reales al momento de notificar, para diagnosticar un NG.
    def __wait_stable(self, cp):
        position = cp['position']
        quaternion = cp['quaternion']
        t_ini = rospy.get_time()
        ok = False  # CAMBIO: ahora devuelve True si quedo bien posicionado y orientado
        while not rospy.is_shutdown() and not self.__stop_requested:
            if (self.__current_position is not None and self.__current_quat is not None
                    and self.__current_speed is not None):
                err_p = self.__dist(self.__current_position, position)
                err_a = self.__quat_angle(self.__current_quat, quaternion)
                if (err_p < self.POS_OK_M and err_a < self.ANG_OK_RAD
                        and self.__current_speed < self.SPEED_OK
                        and (self.__current_ang_speed or 0.0) < self.ANG_SPEED_OK):
                    ok = True
                    break
            elif rospy.get_time() - t_ini > 1.0:
                ok = True  # no hay datos de navegacion: no se puede verificar, se continua
                break
            if rospy.get_time() - t_ini > self.SETTLE_MAX_SEC:
                rospy.logwarn('CP%d: no se estabilizo del todo en %.0fs', cp['checkpoint_id'], self.SETTLE_MAX_SEC)
                break
            rospy.sleep(0.1)
        if self.__current_position is not None and self.__current_quat is not None:
            rospy.loginfo('notificando CP%d con err_pos=%.3f m, err_ang=%.1f deg, vel=%.3f m/s, giro=%.3f rad/s',
                          cp['checkpoint_id'],
                          self.__dist(self.__current_position, position),
                          math.degrees(self.__quat_angle(self.__current_quat, quaternion)),
                          self.__current_speed or 0.0, self.__current_ang_speed or 0.0)
        return ok

    def __run_user_flow(self, msg):
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA
            # ***********************************************
            t0 = rospy.get_time()

            checkpoints, goal_id = self.__load_checkpoints()
            if not checkpoints:
                rospy.logerr('No se pudieron obtener checkpoints')
            rospy.loginfo('checkpoints recibidos: %s, goal: %s',
                          [c['checkpoint_id'] for c in checkpoints], goal_id)
            route = self.__plan_route(checkpoints, goal_id) if checkpoints else []

            pasados = []
            for cp in route:
                if rospy.is_shutdown() or self.__stop_requested:
                    break
                cp_id = cp['checkpoint_id']
                es_goal = (cp_id == goal_id)
                transcurrido = rospy.get_time() - t0

                if not es_goal and transcurrido > self.MISSION_LIMIT_SEC - self.SAFE_MARGIN_SEC:
                    rospy.logwarn('poco tiempo (%.0fs), salto CP%d', transcurrido, cp_id)
                    continue

                llego = False
                for intento in range(self.MAX_MOVE_RETRIES + 1):
                    if self.__move_to_checkpoint(cp):
                        llego = True
                        break
                    rospy.logwarn('movimiento a CP%d fallo (intento %d)', cp_id, intento + 1)
                    if self.__stop_requested:  # CAMBIO: si fue por un stop, no reintentar
                        break
                if not llego:
                    # CAMBIO: ya NO se detiene la mision; se sigue con el siguiente checkpoint
                    continue

                # CAMBIO: si al estabilizarse sigue fuera de margen (como pudo pasar en el CP2, que salio
                # "outside threshold"), se REENVIA el movimiento hasta 2 veces antes de notificar.
                for correccion in range(3):
                    if self.__wait_stable(cp):
                        break
                    if correccion == 2 or self.__stop_requested:
                        break
                    rospy.logwarn('CP%d: aun fuera de margen, reenvio el movimiento (correccion %d)',
                                  cp_id, correccion + 1)
                    self.__move_to_checkpoint(cp)

                for intento in range(self.MAX_PASS_RETRIES + 1):
                    if self.__notify_checkpoint_passed(cp_id):
                        pasados.append(cp_id)
                        break
                    rospy.sleep(0.5)

                rospy.loginfo('CP%d listo. t=%.0fs. validados=%s', cp_id, rospy.get_time() - t0, pasados)
            # ***********************************************

            if not rospy.is_shutdown():
                self.__notify_mission_finished()
        except Exception as exc:
            rospy.logerr('user flow failed: %s', exc)

    def __callback_start(self, msg):
        if self.__started:
            rospy.logwarn('start callback is already processed')
            return
        self.__started = True
        rospy.loginfo('start %s', msg)
        self.__run_user_flow(msg)

    def __stop_processing(self, request):
        try:
            self.__stop_requested = True
            self.__cancel_if_active(self.__command)
            self.__cancel_if_active(self.__checkpoint_client)
            rospy.loginfo('finish processing')
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('stop processing failed: %s', exc)
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()
