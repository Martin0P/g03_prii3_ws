#!/usr/bin/env python3

import math
import rclpy
import time

from rclpy.node import Node
from rclpy.time import Time
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from tf2_ros import Buffer, TransformListener


def crear_ruta(cx=1.50, cy=1.00, m20=(0.60, 1.40), m21=(2.40, 1.40),
               m22=(0.60, 0.60), m23=(2.40, 0.60)):
    """Ruta del tablero en metros, en el orden exigido por el Sprint 4."""
    return [
        ('Centro inicial', cx, cy, 0.0),
        ('ArUco 20', *m20, 0.0),
        ('ArUco 21', *m21, 0.0),
        ('ArUco 22', *m22, 0.0),
        ('ArUco 23', *m23, 0.0),
        ('Centro final', cx, cy, 0.0),
    ]


class NavegacionOdometria(Node):

    def __init__(self):
        super().__init__('navegacion_odometria')
        self.armed = bool(self.declare_parameter('armed', False).value)
        self.timeout_localizacion = float(
            self.declare_parameter('localization_timeout', 30.0).value)
        self.timeout_aceptacion = float(
            self.declare_parameter('goal_accept_timeout', 30.0).value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        action_name = self.declare_parameter(
            'navigate_action', '/navigate_to_pose').value
        self.cliente_nav = ActionClient(self, NavigateToPose, action_name)
        cx = float(self.declare_parameter('center_x', 1.50).value)
        cy = float(self.declare_parameter('center_y', 1.00).value)
        m20 = (float(self.declare_parameter('aruco_20_x', 0.60).value),
               float(self.declare_parameter('aruco_20_y', 1.40).value))
        m21 = (float(self.declare_parameter('aruco_21_x', 2.40).value),
               float(self.declare_parameter('aruco_21_y', 1.40).value))
        m22 = (float(self.declare_parameter('aruco_22_x', 0.60).value),
               float(self.declare_parameter('aruco_22_y', 0.60).value))
        m23 = (float(self.declare_parameter('aruco_23_x', 2.40).value),
               float(self.declare_parameter('aruco_23_y', 0.60).value))
        self.objetivos = crear_ruta(cx, cy, m20, m21, m22, m23)

    def navegar(self, nombre, x, y, yaw):

        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = x
        pose.pose.position.y = y

        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        goal = NavigateToPose.Goal()
        goal.pose = pose

        self.get_logger().info(
            f'Enviando {nombre}: ({x:.2f}, {y:.2f}) m'
        )

        # Nav2 anuncia la acción antes de terminar sus transiciones de ciclo de
        # vida; reintentar una meta rechazada durante el arranque evita abortar
        # la misión en esa ventana breve.
        limite_aceptacion = time.monotonic() + self.timeout_aceptacion
        handle = None
        while rclpy.ok() and time.monotonic() < limite_aceptacion:
            futuro = self.cliente_nav.send_goal_async(goal)
            while (rclpy.ok() and not futuro.done()
                   and time.monotonic() < limite_aceptacion):
                rclpy.spin_once(self, timeout_sec=0.1)
            if futuro.done():
                handle = futuro.result()
                if handle is not None and handle.accepted:
                    break
            self.get_logger().warning(
                f'{nombre}: Nav2 aún no acepta el objetivo; reintentando.')
            rclpy.spin_once(self, timeout_sec=0.5)

        if handle is None or not handle.accepted:
            self.get_logger().error(f'{nombre}: objetivo no aceptado.')
            return False

        # Esperar a que termine antes de enviar el siguiente
        futuro_resultado = handle.get_result_async()

        rclpy.spin_until_future_complete(
            self, futuro_resultado
        )

        resultado = futuro_resultado.result()

        if (
            resultado is not None
            and resultado.status == GoalStatus.STATUS_SUCCEEDED
        ):
            self.get_logger().info(
                f'{nombre}: ALCANZADO'
            )
            return True

        estado = (
            resultado.status
            if resultado is not None
            else 'desconocido'
        )

        self.get_logger().error(
            f'{nombre}: FALLO (estado {estado})'
        )

        return False

    def ejecutar_mision(self):

        if not self.armed:
            self.get_logger().error(
                'Misión desarmada; usa arm:=true tras verificar Nav2 y la localización.')
            return False

        self.get_logger().info('Esperando TF map → base_link...')
        limite = time.monotonic() + self.timeout_localizacion
        while rclpy.ok() and time.monotonic() < limite:
            if self.tf_buffer.can_transform('map', 'base_link', Time()):
                self.get_logger().info('Localización y TF disponibles.')
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        else:
            self.get_logger().error(
                'TF map → base_link no disponible; misión no iniciada.')
            return False

        self.get_logger().info(
            'Esperando servidor de Nav2...'
        )

        if not self.cliente_nav.wait_for_server(
            timeout_sec=30.0
        ):
            self.get_logger().error(
                'Nav2 no disponible. Mision no iniciada.'
            )
            return

        alcanzados = 0
        total = len(self.objetivos)

        for nombre, x, y, yaw in self.objetivos:

            if not self.navegar(nombre, x, y, yaw):

                self.get_logger().error(
                    f'Mision interrumpida: '
                    f'{alcanzados}/{total} objetivos alcanzados.'
                )

                return

            alcanzados += 1

        self.get_logger().info(
            'MISION COMPLETADA: 4 ArUcos visitados '
            'y regreso al centro.'
        )


def main(args=None):

    rclpy.init(args=args)

    nodo = NavegacionOdometria()

    try:
        nodo.ejecutar_mision()

    except KeyboardInterrupt:
        pass

    except Exception as error:
        if rclpy.ok():
            nodo.get_logger().error(
                f'Mision interrumpida: {error}'
            )

    finally:
        try:
            nodo.destroy_node()
        except KeyboardInterrupt:
            pass

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
