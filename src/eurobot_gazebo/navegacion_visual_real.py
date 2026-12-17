import rclpy
import json
import math
import time

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from geometry_msgs.msg import Twist


class NavegacionVisualReal(Node):

    def __init__(self):
        super().__init__('navegacion_visual_real')

        self.id_robot = 59

        self.objetivos = [20, 21, 22, 23]
        self.indice_objetivo = 0

        self.posiciones_aruco = {}

        self.posicion_robot = None
        self.yaw_robot = None
        self.ultima_deteccion = 0.0

        # Guardar posicion inicial
        self.posicion_inicial = None
        self.regresando = False

        # Parametros de navegacion
        self.distancia_llegada = 0.05
        self.primera_lectura_en_destino = None
        self.tolerancia_angular = 0.15

        self.k_v = 0.4
        self.k_w = 1.2

        self.velocidad_max = 0.64
        self.giro_max = 0.35
        self.aceleracion_angular = 0.6
        self.aceleracion_lineal = 0.45
        self.ultimo_mando = Twist()
        self.instante_mando = time.monotonic()

        self.giro_correccion = 0.15
        self.orientado = False

        self.offset_yaw = 0.0
        self.finalizado = False

        # Publicador del robot 3
        self.pub_vel = self.create_publisher(
            Twist,
            '/robot3/cmd_vel',
            10
        )

        # Suscripciones a la camara cenital
        self.suscripciones = []

        for id_aruco in self.objetivos + [self.id_robot]:

            sub = self.create_subscription(
                String,
                f'/overhead_camera/aruco_{id_aruco}',
                self.callback_aruco,
                qos_profile_sensor_data
            )

            self.suscripciones.append(sub)

        self.timer = self.create_timer(
            0.1,
            self.navegar
        )

        self.get_logger().info(
            'Robot 59 - Navegacion iniciada'
        )

    def parar(self):

        self.ultimo_mando = Twist()
        self.instante_mando = time.monotonic()
        self.pub_vel.publish(self.ultimo_mando)

    def callback_aruco(self, msg):

        try:

            datos = json.loads(msg.data)

            id_aruco = int(datos['id'])

            x = float(datos['x'])
            y = float(datos['y'])
            yaw = float(datos['yaw'])

        except (ValueError, KeyError, TypeError):

            return

        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return

        # Actualizar posicion del robot
        if id_aruco == self.id_robot:

            self.posicion_robot = (x, y)
            self.yaw_robot = yaw + self.offset_yaw
            self.ultima_deteccion = time.monotonic()

            # Guardar la posicion inicial una sola vez
            if self.posicion_inicial is None:

                self.posicion_inicial = (x, y)

                self.get_logger().info(
                    f'Posicion inicial guardada: '
                    f'x={x:.3f}, y={y:.3f}'
                )

        # Guardar posiciones de los objetivos
        elif id_aruco in self.objetivos:

            if id_aruco not in self.posiciones_aruco:

                self.get_logger().info(
                    f'ArUco {id_aruco} guardado: '
                    f'x={x:.3f}, y={y:.3f}'
                )

            self.posiciones_aruco[id_aruco] = (x, y)

    def navegar(self):

        if self.finalizado:

            self.parar()
            return

        # Esperar los cuatro objetivos
        if len(self.posiciones_aruco) < len(self.objetivos):

            self.parar()

            self.get_logger().info(
                'Esperando los cuatro objetivos',
                throttle_duration_sec=2.0
            )

            return

        # Comprobar posicion del robot
        if self.posicion_robot is None:

            self.parar()

            self.get_logger().warning(
                'ArUco 59 no detectado',
                throttle_duration_sec=2.0
            )

            return

        # Parar si perdemos el robot
        if time.monotonic() - self.ultima_deteccion > 0.5:

            self.primera_lectura_en_destino = None

            self.parar()
            self.orientado = False

            self.get_logger().warning(
                'Deteccion del robot perdida',
                throttle_duration_sec=2.0
            )

            return

        # Seleccionar destino
        if self.regresando:

            id_objetivo = 'INICIO'

            x_objetivo, y_objetivo = (
                self.posicion_inicial
            )

        else:

            id_objetivo = self.objetivos[
                self.indice_objetivo
            ]

            x_objetivo, y_objetivo = (
                self.posiciones_aruco[id_objetivo]
            )

        x_robot, y_robot = self.posicion_robot

        # Calcular distancia
        dx = x_objetivo - x_robot
        dy = y_objetivo - y_robot

        distancia = math.hypot(dx, dy)

        # Calcular error angular
        angulo_objetivo = math.atan2(dy, dx)

        error = angulo_objetivo - self.yaw_robot

        error = math.atan2(
            math.sin(error),
            math.cos(error)
        )

        # Comprobar llegada
        if distancia <= self.distancia_llegada:

            self.parar()
            self.orientado = False

            # Confirmar con otra lectura del 59 mientras el robot está parado.
            if self.primera_lectura_en_destino is None:
                self.primera_lectura_en_destino = self.ultima_deteccion
                return
            if self.ultima_deteccion <= self.primera_lectura_en_destino:
                return
            self.primera_lectura_en_destino = None

            # Si hemos regresado al inicio
            if self.regresando:

                self.finalizado = True

                self.get_logger().info(
                    'Posicion inicial alcanzada'
                )

                self.get_logger().info(
                    'Recorrido completado'
                )

                return

            self.get_logger().info(
                f'ArUco {id_objetivo} alcanzado (error visual: {distancia * 100:.1f} cm)'
            )

            self.indice_objetivo += 1

            # Si hemos terminado los cuatro ArUcos
            if self.indice_objetivo == len(self.objetivos):

                self.regresando = True

                self.get_logger().info(
                    'Todos los ArUcos alcanzados'
                )

                self.get_logger().info(
                    'Regresando a la posicion inicial'
                )

            else:

                self.get_logger().info(
                    f'Navegando hacia ArUco '
                    f'{self.objetivos[self.indice_objetivo]}'
                )

            return

        self.primera_lectura_en_destino = None
        velocidad = Twist()

        # FASE 1: orientarse hacia el objetivo
        if not self.orientado:

            if abs(error) > self.tolerancia_angular:

                velocidad.angular.z = max(
                    -self.giro_max,
                    min(self.k_w * error, self.giro_max)
                )

            else:

                self.orientado = True

                self.get_logger().info(
                    'Robot orientado. Comenzando avance'
                )

        # FASE 2: avanzar sin paradas intermedias
        if self.orientado:

            # Reorientar si la desviacion es excesiva
            if abs(error) > math.radians(30):

                self.orientado = False
                self.parar()

                self.get_logger().warning(
                    'Desviacion excesiva. Reorientando'
                )

                return

            # Avanzar hacia el objetivo
            velocidad.linear.x = min(
                self.k_v * distancia,
                self.velocidad_max
            )

            # Corregir suavemente durante el avance
            velocidad.angular.z = max(
                -self.giro_correccion,
                min(
                    self.k_w * error,
                    self.giro_correccion
                )
            )

        ahora = time.monotonic()
        intervalo = ahora - self.instante_mando
        if intervalo >= 0.5:
            self.parar()
            return
        dt = min(intervalo, 0.1)
        paso = self.aceleracion_angular * dt
        cambio = velocidad.angular.z - self.ultimo_mando.angular.z
        velocidad.angular.z = self.ultimo_mando.angular.z + max(-paso, min(cambio, paso))
        velocidad.linear.x = min(
            velocidad.linear.x, self.ultimo_mando.linear.x + self.aceleracion_lineal * dt
        )
        self.ultimo_mando = velocidad
        self.instante_mando = ahora

        # Publicar velocidades
        self.pub_vel.publish(velocidad)

        fase = 'AVANZANDO' if self.orientado else 'GIRANDO'

        self.get_logger().info(
            f'Objetivo: {id_objetivo} | '
            f'Fase: {fase} | '
            f'Distancia: {distancia:.3f} m | '
            f'Error: {math.degrees(error):.1f} grados | '
            f'Lineal: {velocidad.linear.x:.3f} | '
            f'Angular: {velocidad.angular.z:.3f}',
            throttle_duration_sec=1.0
        )


def main():

    rclpy.init()

    nodo = NavegacionVisualReal()

    try:

        rclpy.spin(nodo)

    except KeyboardInterrupt:

        pass

    finally:

        try:
            if rclpy.ok():
                nodo.parar()
        except KeyboardInterrupt:
            pass

        try:
            nodo.destroy_node()
        except KeyboardInterrupt:
            pass

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
