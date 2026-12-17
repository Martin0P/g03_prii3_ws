import rclpy
import json
import math
import time

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from geometry_msgs.msg import Twist


def limitar_cambio(actual, objetivo, paso):
    return actual + max(-paso, min(objetivo - actual, paso))


def normalizar_angulo(error):
    return math.atan2(math.sin(error), math.cos(error))


def avanzar_ruta(indice, cantidad):
    """Avanza como máximo hasta el final de la ruta y devuelve si terminó."""
    siguiente = min(indice + 1, cantidad)
    return siguiente, siguiente >= cantidad


def crear_ruta_visual(target_ids):
    if not target_ids or len(set(target_ids)) != len(target_ids):
        raise ValueError('target_ids debe ser una lista no vacía y sin duplicados')
    return [*target_ids, 'centro']


def velocidades_proporcionales(distancia, error, avanzar, k_v=0.4, k_w=1.2,
                               velocidad_max=0.30, giro_max=0.35,
                               angulo_salida=math.radians(18)):
    error = normalizar_angulo(error)
    factor_rumbo = max(0.0, 1.0 - (abs(error) / angulo_salida) ** 2)
    lineal = min(k_v * distancia, velocidad_max) * factor_rumbo if avanzar else 0.0
    angular = max(-giro_max, min(k_w * error, giro_max))
    return lineal, angular


def pixel_vector_a_tablero(du, dv, marcas):
    """Transforma un desplazamiento de imagen a los ejes locales del tablero."""
    ax = (marcas[21][0] - marcas[20][0]) / 1.8
    ay = (marcas[21][1] - marcas[20][1]) / 1.8
    bx = (marcas[21][0] - marcas[23][0]) / 0.8
    by = (marcas[21][1] - marcas[23][1]) / 0.8
    det = ax * by - ay * bx
    if abs(det) < 1:
        raise ValueError('Referencias de tablero degeneradas')
    return (du * by - dv * bx) / det, (dv * ax - du * ay) / det


def angulo_pixel_a_tablero(angulo, marcas):
    """Convierte el rumbo de imagen (Y hacia abajo) a rumbo del tablero."""
    dx, dy = pixel_vector_a_tablero(math.cos(angulo), math.sin(angulo), marcas)
    return math.atan2(dy, dx)


# Desplazamiento observado del 59 respecto al marcador del suelo (u, v).
# Calibración con el chasis colocado en los cuatro puntos de I3L7.
OFFSET_PX = {20: (52.2, -45.1), 21: (-0.4, -1.8),
             22: (34.7, -61.0), 23: (-35.9, -60.9)}


def error_visual(objetivo, robot_uv, marcas):
    """Error hasta la referencia calibrada, en píxeles y en ejes del tablero."""
    u, v = marcas[objetivo]
    offset_u, offset_v = OFFSET_PX[objetivo]
    du = u + offset_u - robot_uv[0]
    dv = v + offset_v - robot_uv[1]

    dx, dy = pixel_vector_a_tablero(du, dv, marcas)
    return dx, dy, math.hypot(du, dv)


class NavegacionVisualReal(Node):

    def __init__(self):
        super().__init__('navegacion_visual_real_suave')
        self.id_robot = int(self.declare_parameter('robot_id', 59).value)
        self.objetivos = list(self.declare_parameter('target_ids', [20, 21, 22, 23]).value)
        self.ruta = crear_ruta_visual(self.objetivos)
        self.indice_objetivo = 0
        self.centro_inicial = None

        self.posiciones_aruco = {}

        self.robot_uv = None
        self.yaw_imagen = None
        self.ultima_deteccion = 0.0
        self.timeout_deteccion = float(self.declare_parameter('detection_timeout', 0.5).value)
        self.armed = bool(self.declare_parameter('armed', False).value)

        self.tolerancia_px = {
            20: 15.0,
            21: 8.0,
            22: 15.0,
            23: 25.0
        }
        self.inicio_confirmacion = None
        self.distancia_llegada_centro = 0.10
        self.angulo_entrada = math.radians(8)
        self.angulo_salida = math.radians(18)
        self.avanzando = False

        self.k_v = 0.4
        self.k_w = 1.2

        self.velocidad_max = 0.30
        self.giro_max = 0.35
        self.aceleracion_lineal = 0.15
        self.aceleracion_angular = 0.70
        self.ultimo_mando = Twist()
        self.instante_mando = time.monotonic()

        self.offset_yaw = 0.0
        self.finalizado = False

        # Publicador del robot 3
        self.pub_vel = self.create_publisher(
            Twist, self.declare_parameter('cmd_vel_topic', 'cmd_vel').value, 10)

        # Suscripciones a la camara cenital
        self.suscripciones = []

        prefijo = self.declare_parameter(
            'detection_topic_prefix', '/overhead_camera/aruco_').value
        for id_aruco in self.objetivos + [self.id_robot]:

            sub = self.create_subscription(
                String,
                f'{prefijo}{id_aruco}',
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

        self.avanzando = False
        self.ultimo_mando = Twist()
        self.instante_mando = time.monotonic()
        self.pub_vel.publish(self.ultimo_mando)

    def callback_aruco(self, msg):

        try:

            datos = json.loads(msg.data)

            id_aruco = int(datos['id'])

            x, y = float(datos['x']), float(datos['y'])
            u, v = float(datos['u']), float(datos['v'])
            yaw = float(datos['yaw'])

        except (ValueError, KeyError, TypeError):

            return

        if not all(math.isfinite(v) for v in (x, y, yaw, u, v)):
            return

        # Actualizar posicion del robot
        if id_aruco == self.id_robot:

            self.robot_uv = (u, v)
            if self.centro_inicial is None:
                self.centro_inicial = self.robot_uv
                self.get_logger().info(f"Centro inicial guardado en píxeles: ({u:.1f}, {v:.1f})")
            self.yaw_imagen = yaw
            self.ultima_deteccion = time.monotonic()

        # Guardar posiciones de los objetivos
        elif id_aruco in self.objetivos:

            if id_aruco not in self.posiciones_aruco:

                self.get_logger().info(
                    f'ArUco {id_aruco} guardado: '
                    f'x={x:.3f}, y={y:.3f}'
                )

            self.posiciones_aruco[id_aruco] = (u, v)

    def navegar(self):

        if not self.armed:
            self.parar()
            self.get_logger().warning(
                'Control desarmado; usa arm:=true tras verificar driver y cámara',
                throttle_duration_sec=5.0)
            return

        if self.finalizado:

            self.parar()
            return

        if self.indice_objetivo >= len(self.ruta):
            self.finalizado = True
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
        if self.robot_uv is None:

            self.parar()

            self.get_logger().warning(
                'ArUco 59 no detectado',
                throttle_duration_sec=2.0
            )

            return

        # Parar si perdemos el robot
        ahora = time.monotonic()
        if ahora - self.ultima_deteccion > self.timeout_deteccion:

            self.parar()
            self.inicio_confirmacion = None

            self.get_logger().warning(
                'Deteccion del robot perdida',
                throttle_duration_sec=2.0
            )

            return

        # Los marcadores del tablero son referencias fijas. El robot puede
        # tapar el objetivo actual al acercarse, por lo que sus posiciones
        # guardadas al inicio siguen siendo válidas durante el recorrido.

        # Obtener objetivo actual
        id_objetivo = self.ruta[self.indice_objetivo]

        if id_objetivo == "centro":
            dx, dy = pixel_vector_a_tablero(
                self.centro_inicial[0] - self.robot_uv[0],
                self.centro_inicial[1] - self.robot_uv[1],
                self.posiciones_aruco)
            en_destino = math.hypot(dx, dy) <= self.distancia_llegada_centro
            detalle = f'{100 * math.hypot(dx, dy):.1f} cm'
        else:
            try:
                dx, dy, error_px = error_visual(id_objetivo, self.robot_uv, self.posiciones_aruco)
            except ValueError as error_geometria:
                self.parar()
                self.inicio_confirmacion = None
                self.get_logger().warning(str(error_geometria), throttle_duration_sec=2.0)
                return
            en_destino = error_px <= self.tolerancia_px[id_objetivo]
            detalle = f'{error_px:.1f} px'

        distancia = math.hypot(dx, dy)

        try:
            yaw_robot = angulo_pixel_a_tablero(self.yaw_imagen, self.posiciones_aruco)
        except ValueError as error_geometria:
            self.parar()
            self.get_logger().warning(str(error_geometria), throttle_duration_sec=2.0)
            return

        # Calcular error angular
        angulo_objetivo = math.atan2(dy, dx)

        error = normalizar_angulo(angulo_objetivo - yaw_robot)

        # Comprobar llegada
        if en_destino:

            self.parar()
            if id_objetivo != "centro":
                if self.inicio_confirmacion is None:
                    self.inicio_confirmacion = time.monotonic()
                # Exigir una lectura posterior al frenado antes de cambiar de objetivo.
                if self.ultima_deteccion < self.inicio_confirmacion + 0.2:
                    return
            self.inicio_confirmacion = None

            self.get_logger().info(
                f'Objetivo {id_objetivo} alcanzado (error visual: {detalle})'
            )

            self.indice_objetivo, self.finalizado = avanzar_ruta(
                self.indice_objetivo, len(self.ruta))

            if self.finalizado:

                self.get_logger().info(
                    'Recorrido completado: regreso al centro confirmado'
                )

            else:

                self.get_logger().info(
                    f'Navegando hacia {self.ruta[self.indice_objetivo]}'
                )

            return

        self.inicio_confirmacion = None
        ahora = time.monotonic()
        ajuste_final = id_objetivo != "centro" and distancia < 0.05
        marcha = 1.0
        if ajuste_final:
            # Acotar cada corrección sobre una pose antigua a unos pocos mm.
            if ahora - self.ultima_deteccion > 0.2:
                self.parar()
                return
            if abs(error) > math.pi / 2:
                marcha = -1.0
                error -= math.copysign(math.pi, error)
        intervalo = ahora - self.instante_mando
        if intervalo >= 0.5:
            # El watchdog del driver puede haber detenido el robot.
            self.parar()
            return
        self.instante_mando = ahora
        dt = min(intervalo, 0.1)

        umbral = self.angulo_salida if self.avanzando else self.angulo_entrada
        self.avanzando = abs(error) <= umbral
        lineal, angular = velocidades_proporcionales(
            distancia, error, self.avanzando, self.k_v, self.k_w,
            self.velocidad_max, self.giro_max, self.angulo_salida)
        if ajuste_final and self.avanzando:
            lineal = marcha * max(0.018, lineal)

        velocidad = Twist()
        velocidad.linear.x = limitar_cambio(
            self.ultimo_mando.linear.x, lineal, self.aceleracion_lineal * dt
        )
        velocidad.angular.z = limitar_cambio(
            self.ultimo_mando.angular.z, angular, self.aceleracion_angular * dt
        )
        self.pub_vel.publish(velocidad)
        self.ultimo_mando = velocidad

        # Mostrar informacion por terminal
        self.get_logger().info(
            f'Objetivo: {id_objetivo} | '
            f'Error de posición: {detalle} | '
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
