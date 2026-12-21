#!/usr/bin/python3
# -*- coding:utf-8 -*-
#Se importan bibliotecas
import json
import rospy
import actionlib
import math
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from geometry_msgs.msg import PoseStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType

# Optional IF examples. Uncomment only what your program uses.
# from std_msgs.msg import Time
# from platform_msgs.msg import UserNodeStatus
# from sensor_msgs.msg import Image
from ib2_msgs.msg import Navigation

#Logica del robot, clase principal
class UserTemplate:
    #Se ejecuta una vez al arrancar
    def __init__(self):
        #Registra el programa en ROS
        rospy.init_node('krpc_user')

        # Action client, envia ordenes
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        # Checkpoint client, envia informes de estado
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        # Service client, inicio, termino e informacion de checkpoints
        # Inicializa objetos que mandan a llamar servicios especificos dentro de ROS
        # utiliza ServiceProxy como intermediario para inicializar una tipo funcion, que despues se mandara a llamar
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        # Subscriber, manda un mensaje de tipo user logic y arranca la funcion callback_start, avisa que inicio
        # Marca el mismo inicio  para todos de esta forma
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)  # DO NOT REMOVE THIS LINE

        # Optional subscriber examples.
        # /sensor_fusion/navigation provides the current Int-Ball2 pose, velocity and acceleration.
        # self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)
        # /camera_main/image_raw provides the main camera image.
        # self.__subscriber_camera = rospy.Subscriber('/camera_main/image_raw', Image, self.__callback_camera_image)

        # Service server
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing) # DO NOT REMOVE THIS LINE

        # Variables del programa, usadas para verificar mas adelante
        self.__started = False
        self.__action_active = False

        # Marca una confirmacion para saber si el codigo ya esta cargado para mandar la señal de START
        # espera esta confirmacion para mandar la señal, por lo que no se debe eliminar la linea
        rospy.set_param('/ib2_user/ready', True) # DO NOT REMOVE THIS LINE

    # Manda a llamar el objeto inicializado para comprobar que este correcto START
    def __notify_mission_start(self):
        # Se inicializa el objeto mas arriba para comenzar
        rospy.wait_for_service('/event/mission_start')

        # Variable con un objeto ya inicializado anteriormente
        # Se manda a llamar el objeto y res guarda la respuesta del servidor
        res = self.__mission_start()
        # Manda el mensaje en las variables res.success y res.message
        rospy.loginfo('mission_start result: success=%s message=%s', res.success, res.message)
        return res.success

    # Manda a llamar el objeto inicializado para comprobar que este correcto FINISHED
    def __notify_mission_finished(self):
        # Se inicializa el objeto mas arriba para terminar la mision
        rospy.wait_for_service('/event/mission_finished')
        # Se manda a llamar el objeto y res guarda la respuesta del servidor
        res = self.__mission_finished()
        # Manda el mensaje en las variables res.success y res.message
        rospy.loginfo('mission_finished result: success=%s message=%s', res.success, res.message)
        return res.success

    # Envia un mensaje de el id del checkpoint por el que paso
    def __notify_checkpoint_passed(self, checkpoint_id):
        rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)
        self.__checkpoint_client.wait_for_server()

        # Crea un objeto goal, utilizando la biblioteca importada de kibo
        goal = CheckpointPassedGoal()
        # Guarda el valor de la variable checkpoint del campo checkpoint_id
        goal.checkpoint_id = checkpoint_id
        # Manda el mensaje del id checkpoint a la competencia
        self.__checkpoint_client.send_goal(goal)
        while not rospy.is_shutdown():
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
                result = self.__checkpoint_client.get_result()
                rospy.loginfo('checkpoint_passed result: %s', result)
                return result.success
        if rospy.is_shutdown():
            self.__checkpoint_client.cancel_goal()
            rospy.logwarn('checkpoint_passed action cancelled by node shutdown')
        return False

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint:
                return int(checkpoint[key])
        return None

    def __obtiene_todoslos_checkpoints(self):

        # Espera hasta que el servicio este disponible
        rospy.wait_for_service('/mission/get_checkpoints')

        # Solicita los checkpoints al simulador
        res = self.__checkpoints()

        if not res.success:
            rospy.logwarn("No se pudieron obtener los checkpoints")
            return None

        try:
            # Convierte la respuesta JSON a un diccionario
            payload = json.loads(res.message)

            # Obtiene el ID del punto final (Goal)
            goalpoint_id = int(payload['goalpoint_id'])

            # Obtiene todos los checkpoints
            checkpoints = payload.get(
                'checkpoints',
                payload.get('Checkpoints', [])
            )

            result = []

            # Recorre los checkpoints del JSON
            for checkpoint in checkpoints:

                if not isinstance(checkpoint, dict):
                    continue

                checkpoint_id = self.__get_checkpoint_id(checkpoint)

                if checkpoint_id is None:
                    continue

                # Obtiene las coordenadas
                position = checkpoint.get('position')

                if not isinstance(position, list) or len(position) < 3:
                    rospy.logwarn(
                        "Checkpoint %d sin posicion valida",
                        checkpoint_id
                    )
                    continue

                # Obtiene la orientacion
                quaternion = [0.0, 0.0, 0.0, 1.0]

                attitude = checkpoint.get('attitude')

                if isinstance(attitude, dict):
                    q = attitude.get('quaternion')

                    if isinstance(q, list) and len(q) >= 4:
                        quaternion = q

                # Guarda la informacion del checkpoint
                result.append({
                    'checkpoint_id': checkpoint_id,
                    'position': [
                        float(position[0]),
                        float(position[1]),
                        float(position[2])
                    ],
                    'quaternion': [float(v) for v in quaternion[:4]]
                })

            # Devuelve checkpoints y Goal
            return {
                'checkpoints': result,
                'goalpoint_id': goalpoint_id
            }

        except Exception as e:
            rospy.logwarn("Error leyendo JSON: %s", e)
            return None

    def __organizar_ruta_manual(self, checkpoints, goalpoint_id):

        # Ruta establecida en nuestro cuaderno
        ruta_manual = [
            6, 9, 8, 10, 11, 5,
            4, 3, 2, 1, 7, 12
        ]

        # Crear diccionario con los checkpoints recibidos
        checkpoints_por_id = {
            cp['checkpoint_id']: cp
            for cp in checkpoints
        }

        # Identificar checkpoints disponibles
        ids_disponibles = set(checkpoints_por_id.keys())

        rospy.loginfo(
            "Checkpoints disponibles: %s",
            sorted(ids_disponibles)
        )

        # Verificar que exista el Goal
        if goalpoint_id not in checkpoints_por_id:
            rospy.logerr(
                "Goal %d no encontrado en el JSON",
                goalpoint_id
            )
            return None

        # Separar el Goal de los checkpoints intermedios
        ids_intermedios = ids_disponibles - {goalpoint_id}

        # Comprobar si hay checkpoints no contemplados
        faltantes = ids_intermedios - set(ruta_manual)

        if faltantes:
            rospy.logerr(
                "Checkpoints fuera de la ruta manual: %s",
                sorted(faltantes)
            )
            return None

        # Construir la ruta con los checkpoints disponibles
        ruta_final = []

        for checkpoint_id in ruta_manual:

            # No visitar el Goal antes de tiempo
            if checkpoint_id == goalpoint_id:
                continue

            # Agregar solo los checkpoints existentes
            if checkpoint_id in ids_intermedios:

                ruta_final.append(
                    checkpoints_por_id[checkpoint_id]
                )

        # Agregar el Goal como ultimo destino
        ruta_final.append(
            checkpoints_por_id[goalpoint_id]
        )

        # Mostrar la ruta definitiva
        rospy.loginfo(
            "Ruta manual adaptada: %s",
            [cp['checkpoint_id'] for cp in ruta_final]
        )

        return ruta_final
    
    def __move_to_checkpoint(self, checkpoint_target):

        position = checkpoint_target['position']
        quaternion = checkpoint_target['quaternion']
        checkpoint_id = checkpoint_target['checkpoint_id']

        rospy.loginfo(
            "Intentando mover al CP%d",
            checkpoint_id
        )

        rospy.loginfo(
            "Posicion objetivo: x=%.3f y=%.3f z=%.3f",
            position[0],
            position[1],
            position[2]
        )

        rospy.loginfo(
            "Orientacion: qx=%.4f qy=%.4f qz=%.4f qw=%.4f",
            quaternion[0],
            quaternion[1],
            quaternion[2],
            quaternion[3]
        )

        # Comprobar disponibilidad del controlador
        if not self.__command.wait_for_server(rospy.Duration(10.0)):
            rospy.logerr("Servidor /ctl/command no disponible")
            return False

        # Crear posicion y orientacion objetivo
        target = PoseStamped()

        target.header.stamp = rospy.Time.now()

        target.pose.position.x = position[0]
        target.pose.position.y = position[1]
        target.pose.position.z = position[2]

        target.pose.orientation.x = quaternion[0]
        target.pose.orientation.y = quaternion[1]
        target.pose.orientation.z = quaternion[2]
        target.pose.orientation.w = quaternion[3]

        # Crear comando de movimiento absoluto
        command_type = CtlStatusType(
            type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET
        )

        goal = CtlCommandGoal(
            target=target,
            type=command_type
        )

        self.__action_active = True

        try:

            rospy.loginfo("Enviando comando al controlador")

            self.__command.send_goal(goal)

            while not rospy.is_shutdown():

                if self.__command.wait_for_result(rospy.Duration(0.2)):

                    result = self.__command.get_result()

                    state = self.__command.get_state()

                    rospy.logwarn(
                        "CP%d - Estado de accion: %s",
                        checkpoint_id,
                        state
                    )

                    rospy.logwarn(
                        "CP%d - Resultado del controlador: %s",
                        checkpoint_id,
                        result
                    )

                    if result is None:
                        rospy.logerr("El controlador no devolvio resultado")
                        return False

                    if result.type == CtlCommandResult.TERMINATE_SUCCESS:

                        rospy.loginfo(
                            "Movimiento al CP%d completado",
                            checkpoint_id
                        )

                        return True

                    rospy.logerr(
                        "Movimiento al CP%d rechazado o fallido",
                        checkpoint_id
                    )

                    return False

            self.__command.cancel_goal()
            return False

        finally:
            self.__action_active = False
    
    def __run_user_flow(self, msg):

        try:
            # 1. Notificar el inicio de la mision
            if not self.__notify_mission_start():
                return

            # 2. Obtener los datos del JSON
            datos = self.__obtiene_todoslos_checkpoints()

            if not isinstance(datos, dict):
                rospy.logerr("No se obtuvieron los checkpoints")
                return

            checkpoints = datos['checkpoints']
            goalpoint_id = datos['goalpoint_id']

            # 3. Organizar los checkpoints segun nuestra hoja
            ruta_final = self.__organizar_ruta_manual(
                checkpoints,
                goalpoint_id
            )

            if ruta_final is None:
                rospy.logerr("No se pudo construir la ruta")
                return

            # 4. Mostrar el orden de recorrido
            rospy.loginfo(
                "Ruta que seguira Int-Ball2: %s",
                [cp['checkpoint_id'] for cp in ruta_final]
            )

            # 5. Recorrer todos los checkpoints
            for checkpoint_target in ruta_final:

                if rospy.is_shutdown():
                    return

                checkpoint_id = checkpoint_target['checkpoint_id']

                rospy.loginfo(
                    "Dirigiendose al CP%d",
                    checkpoint_id
                )

                # Moverse a las coordenadas del JSON
                if not self.__move_to_checkpoint(checkpoint_target):

                    rospy.logerr(
                        "Error al alcanzar CP%d",
                        checkpoint_id
                    )
                    return

                # Notificar checkpoint alcanzado
                if not self.__notify_checkpoint_passed(checkpoint_id):

                    rospy.logerr(
                        "Checkpoint %d no aceptado",
                        checkpoint_id
                    )
                    return

                rospy.loginfo(
                    "Checkpoint %d completado",
                    checkpoint_id
                )

            # 6. Finalizar la mision
            if not rospy.is_shutdown():

                rospy.loginfo("Ruta manual completada")

                self.__notify_mission_finished()

        except Exception as exc:

            rospy.logerr(
                "Error durante la mision: %s",
                exc
            )
        
    # Con la variable anteriormente inicializada, self.__started llama la funcion, recibe la señal START
    # devuelve el valor ed true si ya fue recibida, evitando que se ejecute dos veces
    def __callback_start(self, msg):
        if self.__started:
            rospy.logwarn('start callback is already processed')
            return
        self.__started = True

        rospy.loginfo('start %s', msg)
        self.__run_user_flow(msg)

    # Optional subscriber callback examples.
    # def __callback_nav(self, data):
    #     position = data.pose.pose.position
    #     orientation = data.pose.pose.orientation
    #     rospy.loginfo('current pose: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
    #                   position.x, position.y, position.z,
    #                   orientation.x, orientation.y, orientation.z, orientation.w)
    #
    # def __callback_camera_image(self, data):
    #     rospy.loginfo('camera image: width=%d height=%d encoding=%s',
    #                   data.width, data.height, data.encoding)

    def __stop_processing(self, request):
        try:
            if self.__action_active:
                self.__command.cancel_goal()
            rospy.loginfo('finish processing')
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('stop processing failed: %s', exc)
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()

if __name__ == '__main__':
    UserTemplate().run()
