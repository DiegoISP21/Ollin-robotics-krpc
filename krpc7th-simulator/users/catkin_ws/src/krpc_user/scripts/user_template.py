#!/usr/bin/python3
# -*- coding:utf-8 -*-
#Se importan bibliotecas
import json
import rospy
import actionlib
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
# from ib2_msgs.msg import Navigation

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

    # Establece las coordenadas por defecto de el checkpoint inicial, si es que no detecta ningun checkpoint
    # el JSON esta mal formateado
    def __resolve_first_checkpoint_target(self):
        default_target = {
            'checkpoint_id': 1,
            'position': [0.0, 0.0, 0.0],
            'quaternion': [0.0, 0.0, 0.0, 1.0], # Se define asi a una orientacion neutra inicial, sin rotacion
        }
        # Espera la inicializacion al conseguir los checkpoints
        rospy.wait_for_service('/mission/get_checkpoints')
        # Guarda el metodo inicializado en res
        res = self.__checkpoints()
        # Manda mensaje
        rospy.loginfo('get_checkpoints result: success=%s message=%s', res.success, res.message)
        # Si no hay checkpoints enviar coodenadas de inicio
        if not res.success:
            return default_target

        try:
            payload = json.loads(res.message)
            # Se agrega temporalmente
            rospy.loginfo("PAYLOAD = %s", payload)
            ###-------------##

            checkpoints = payload.get('checkpoints', payload.get('Checkpoints', []))
            checkpoints = [cp for cp in checkpoints if isinstance(cp, dict) and self.__get_checkpoint_id(cp) is not None]
            if not checkpoints:
                rospy.logwarn('No checkpoints found in payload')
                return default_target

            checkpoint = min(checkpoints, key=self.__get_checkpoint_id)
            position = checkpoint.get('position', default_target['position'])

            if not (isinstance(position, list) and len(position) >= 3):
                rospy.logwarn('Invalid checkpoint position format')
                return default_target
                #
            quaternion = default_target['quaternion']
            attitude = checkpoint.get('attitude')
            if isinstance(attitude, dict):
                attitude_quaternion = attitude.get('quaternion')
                if isinstance(attitude_quaternion, list) and len(attitude_quaternion) >= 4:
                    quaternion = attitude_quaternion

            return {
                'checkpoint_id': self.__get_checkpoint_id(checkpoint),
                'position': [float(position[0]), float(position[1]), float(position[2])],
                'quaternion': [float(quaternion[0]), float(quaternion[1]), float(quaternion[2]), float(quaternion[3])],
            }
        except Exception as e:
            rospy.logwarn('Failed to parse checkpoints payload: %s', e)

        return default_target

    def __obtiene_todoslos_checkpoints(self):
        # Espera la inicializacion al conseguir los checkpoints
        rospy.wait_for_service('/mission/get_checkpoints')
        # Se guardan los chekpoints en res
        res = self.__checkpoints()

        # Regresa la lista por seguridad, en caso de que no mande una confirmacion, vacia
        if not res.success:
            return []

        # Tiene un except debajo en caso de que no se pueda ejecutar
        try:
            # Guarda lo que se guardo en el archivo JSON a un diccionario
            payload = json.loads(res.message)

            # Obtiene la lista de chekpoints, ya sea con c o C
            checkpoints = payload.get(
                'checkpoints',
                payload.get('Checkpoints', []) # Verifica en caso de error con una lista vacia
            )
            # Agregar verificacion a los checkpoints sobre cuales estan activos y cuales no :(
            checkpoints = [
                cp for cp in checkpoints
                if isinstance(cp, dict) #Diccionario
                and self.__get_checkpoint_id(cp) is not None
                # Obtiene los checkpoints por orden de su id
            ]
            # Guarda los checkpoints verificados
            result = []
            # Recorre la lista checkpints, con su posicion
            for checkpoint in checkpoints:
                position = checkpoint.get('position')

                # Verifica que tenga posiciones validas
                if not position:
                    continue
                # Orientacion con el cuaternion, arriba tambien se establecio una orientacion inicial
                quaternion = [0.0, 0.0, 0.0, 1.0]
                # investigar bien esta parte
                attitude = checkpoint.get('attitude')
                # Comprueba que el diccionario que se creo anteriormente sea valido, no vacio, valido
                if isinstance(attitude, dict):
                    # Obtiene el cuaternion de la posicion inicial y lo guarda en q, orientacion
                    q = attitude.get('quaternion')
                    # Verifica la lista que se paso en q y su longitud de q, 4
                    if isinstance(q, list) and len(q) >= 4:
                        quaternion = q
                # Concatena en la lista en donde se guardaron los checkpoints
                result.append({
                    # Concatena ID, posicion y el cuaternion
                    'checkpoint_id': self.__get_checkpoint_id(checkpoint),
                    'position': [
                        float(position[0]),
                        float(position[1]),
                        float(position[2])
                    ],
                    'quaternion': quaternion
                })
            # Devuelve result, la lista del cuaternion con los elementos mencionados
            return result
        # verificacion en caso de que haya error
        except Exception as e:
            # Error en la consola de e
            rospy.logwarn(str(e))
            # Regresa la lista vacia
            return []

    def __move_to_checkpoint(self, checkpoint_target):
        position = checkpoint_target['position']
        quaternion = checkpoint_target['quaternion']
        rospy.loginfo(
            'moving to checkpoint_id=%d: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
            checkpoint_target['checkpoint_id'],
            position[0], position[1], position[2],
            quaternion[0], quaternion[1], quaternion[2], quaternion[3]
        )

        target = PoseStamped()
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
            self.__command.send_goal(goal)
            while not rospy.is_shutdown():
                if self.__command.wait_for_result(rospy.Duration(0.2)):
                    result = self.__command.get_result()
                    rospy.loginfo('move command result: %s', result)
                    return result.type == CtlCommandResult.TERMINATE_SUCCESS
            if rospy.is_shutdown():
                self.__command.cancel_goal()
                rospy.logwarn('move command cancelled by node shutdown')
            return False
        finally:
            self.__action_active = False

    def __run_user_flow(self, msg):
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA: define route planning and game-specific flow here.
            # ***********************************************
            """
            checkpoint_target = self.__resolve_first_checkpoint_target()
            if not self.__move_to_checkpoint(checkpoint_target):
                return
            if not self.__notify_checkpoint_passed(checkpoint_target['checkpoint_id']):
                return
            # ***********************************************
            """
            ## Ahora debe verificar cuales estan activos y cuales no, porque recorre todos, y necesita velocidad
            checkpoints = self.__obtiene_todoslos_checkpoints()

            rospy.loginfo(
                "Se encontraron %d checkpoints",
                len(checkpoints)
            )

            for checkpoint_target in checkpoints:

                rospy.loginfo(
                    "Moviendo a checkpoint %d",
                    checkpoint_target['checkpoint_id']
                )

                if not self.__move_to_checkpoint(checkpoint_target):
                    return

                rospy.sleep(1)

                if not self.__notify_checkpoint_passed(
                    checkpoint_target['checkpoint_id']
                ):
                    return
            if not rospy.is_shutdown():
                self.__notify_mission_finished()
        except Exception as exc:
            rospy.logerr('user flow failed: %s', exc)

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
