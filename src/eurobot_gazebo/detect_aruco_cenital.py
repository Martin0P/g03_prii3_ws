#!/usr/bin/env python3

import json
import math
import time

import cv2
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge


def detectar_en_imagen(imagen, diccionario, front_edge, robot_id,
                       detector=None, parametros=None):
    """Devuelve la imagen anotada y los marcadores visibles del fotograma."""
    salida = imagen.copy()
    gris = cv2.cvtColor(imagen, cv2.COLOR_BGR2GRAY)
    if detector is not None:
        esquinas, ids, _ = detector.detectMarkers(gris)
    else:
        esquinas, ids, _ = cv2.aruco.detectMarkers(
            gris, diccionario, parameters=parametros)

    detecciones = {}
    if ids is None:
        return salida, detecciones

    for i, raw_id in enumerate(ids.flatten()):
        identificador = int(raw_id)
        puntos = esquinas[i][0]
        u, v = map(float, puntos.mean(axis=0))
        dato = {'x': u, 'y': v, 'u': u, 'v': v}
        if identificador == robot_id:
            lado = (puntos[front_edge] + puntos[(front_edge + 1) % 4]) / 2
            dato['yaw'] = math.atan2(float(lado[1]) - v, float(lado[0]) - u)

        detecciones[identificador] = dato
        centro = (round(u), round(v))
        cv2.circle(salida, centro, 4, (0, 255, 255), -1)
        cv2.putText(salida, str(identificador), (centro[0] + 8, centro[1] - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        if identificador == robot_id:
            angulo = dato['yaw']
            extremo = (round(u + 45 * math.cos(angulo)),
                       round(v + 45 * math.sin(angulo)))
            cv2.arrowedLine(salida, centro, extremo, (0, 255, 0), 3)
    return salida, detecciones


def serializar_deteccion(identificador, dato):
    """Formato individual común para `ros2 topic echo` y navegación visual."""
    payload = {
        'id': int(identificador),
        'x': float(dato['x']),
        'y': float(dato['y']),
        'u': float(dato['u']),
        'v': float(dato['v']),
        'yaw': float(dato.get('yaw', 0.0)),
    }
    if not all(math.isfinite(value) for key, value in payload.items() if key != 'id'):
        raise ValueError('La detección contiene coordenadas no finitas')
    return json.dumps(payload, allow_nan=False)


class DetectorArucoCenital(Node):

    def __init__(self):
        super().__init__('detector_aruco_cenital')

        self.bridge = CvBridge()
        self.robot_id = self.declare_parameter('robot_id', 53).value
        self.front_edge = self.declare_parameter('front_edge', 3).value
        if self.front_edge not in range(4):
            raise ValueError('front_edge debe estar entre 0 y 3')

        # Diccionario exigido por el profesor
        self.diccionario = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_100
        )

        # Compatibilidad con distintas versiones de OpenCV
        if hasattr(cv2.aruco, 'DetectorParameters'):
            parametros = cv2.aruco.DetectorParameters()
        else:
            parametros = cv2.aruco.DetectorParameters_create()

        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detector = cv2.aruco.ArucoDetector(
                self.diccionario,
                parametros
            )
        else:
            self.detector = None
            self.parametros = parametros

        # Parametro para seleccionar la camara
        self.declare_parameter(
            'image_topic',
            '/overhead_camera/image_raw'
        )

        topic_imagen = self.get_parameter(
            'image_topic'
        ).value

        # Suscripcion a la camara cenital
        self.suscriptor = self.create_subscription(
            Image,
            topic_imagen,
            self.callback_imagen,
            qos_profile_sensor_data
        )

        # Publicadores individuales de cada ArUco
        self.publicadores = {}

        # Publicador de todas las detecciones
        self.pub_detecciones = self.create_publisher(
            String,
            '/overhead_camera/detections',
            10
        )
        self.pub_visual = self.create_publisher(
            String, '/overhead_camera/visual_detections', 1
        )
        self.pub_debug = self.create_publisher(
            Image, '/overhead_camera/debug_image', 1
        )

        # Control de mensajes por terminal
        self.ultimo_log = 0.0

        self.get_logger().info(
            'Detector ArUco cenital iniciado'
        )

        self.get_logger().info(
            f'Camara: {topic_imagen}'
        )
        self.get_logger().info(
            f'ArUco del robot: {self.robot_id}, lado frontal: {self.front_edge}')

    def callback_imagen(self, msg):

        try:
            imagen = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            imagen, detectados = detectar_en_imagen(
                imagen, self.diccionario, self.front_edge, self.robot_id,
                detector=self.detector,
                parametros=getattr(self, 'parametros', None))

            resultados = []
            detecciones = {}

            for identificador, dato in detectados.items():
                deteccion = dict(dato)
                if identificador == self.robot_id:
                    deteccion['heading_rad'] = dato['yaw']
                detecciones[str(identificador)] = deteccion
                texto = (f'ID: {identificador}, X: {dato["x"]:.2f} px, '
                         f'Y: {dato["y"]:.2f} px')
                resultados.append((identificador, texto))

                if identificador not in self.publicadores:
                    nombre_topic = f'/overhead_camera/aruco_{identificador}'
                    self.publicadores[identificador] = self.create_publisher(
                        String, nombre_topic, 10)
                    self.get_logger().info(f'Nuevo ArUco: {identificador}')

                # JSON compatible con navegacion_visual_real(_suave); x/y y u/v
                # representan píxeles y yaw_rad se refiere a los ejes de imagen.
                self.publicadores[identificador].publish(
                    String(data=serializar_deteccion(identificador, dato)))

            # Ordenar por identificador
            resultados.sort(key=lambda elemento: elemento[0])

            # Publicar todas las detecciones
            texto_total = (
                ' | '.join(texto for _, texto in resultados)
                if resultados
                else 'Sin ArUcos detectados'
            )

            self.pub_detecciones.publish(
                String(data=texto_total)
            )
            self.pub_visual.publish(String(data=json.dumps(detecciones)))
            if self.pub_debug.get_subscription_count():
                debug = self.bridge.cv2_to_imgmsg(imagen, encoding='bgr8')
                debug.header = msg.header
                self.pub_debug.publish(debug)

            # Mostrar informacion una vez por segundo
            tiempo_actual = time.monotonic()

            if tiempo_actual - self.ultimo_log >= 1.0:

                self.get_logger().info(texto_total)

                self.ultimo_log = tiempo_actual

        except Exception as error:

            self.get_logger().error(str(error))


def main(args=None):

    rclpy.init(args=args)

    nodo = DetectorArucoCenital()

    try:
        rclpy.spin(nodo)

    except KeyboardInterrupt:
        pass

    finally:
        try:
            nodo.destroy_node()
        except KeyboardInterrupt:
            pass

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
