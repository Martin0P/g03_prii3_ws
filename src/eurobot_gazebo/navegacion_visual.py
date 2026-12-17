#!/usr/bin/env python3
"""Control visual de Eurobot a partir de los marcadores de la cámara cenital."""

import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String


class NavegacionVisual(Node):

    def __init__(self):
        super().__init__('navegacion_visual')
        self.robot_id = str(self.declare_parameter('robot_id', 53).value)
        ids = self.declare_parameter('waypoints', [20]).value
        if not ids or any(i not in range(20, 24) for i in ids):
            raise ValueError('waypoints debe contener IDs del 20 al 23')
        self.ruta = [str(i) for i in ids]
        if self.declare_parameter('return_to_start', False).value:
            self.ruta.append('centro')

        self.tolerancia = self.declare_parameter('arrival_px', 25.0).value
        self.timeout = self.declare_parameter('vision_timeout', 0.6).value
        if self.tolerancia <= 0 or self.timeout <= 0:
            raise ValueError('arrival_px y vision_timeout deben ser positivos')

        detecciones = self.declare_parameter(
            'detections_topic', '/overhead_camera/visual_detections'
        ).value
        cmd_vel = self.declare_parameter('cmd_vel_topic', 'cmd_vel').value
        self.pub_velocidad = self.create_publisher(Twist, cmd_vel, 10)
        self.suscripcion = self.create_subscription(String, detecciones, self.recibir, 1)
        self.temporizador = self.create_timer(0.05, self.controlar)

        self.posiciones = {}
        self.robot = None
        self.ultima_lectura = 0.0
        self.ultimo_log = 0.0
        self.recibio_imagen = False
        self.indice = 0
        self.avanzando = False
        self.distancia_referencia = math.inf
        self.tiempo_sin_progreso = 0.0
        self.ultimo_avance = None
        self.estado = ''
        self.completada = False
        self.abortada = False

        self.get_logger().info('Ruta visual: ' + ' -> '.join(self.ruta))

    def recibir(self, mensaje):
        try:
            detecciones = json.loads(mensaje.data)
            if not isinstance(detecciones, dict):
                raise ValueError('se esperaba un objeto de detecciones')
            self.recibio_imagen = True
            for objetivo in self.ruta:
                if objetivo in detecciones and objetivo != 'centro':
                    marca = detecciones[objetivo]
                    posicion = (float(marca['x']), float(marca['y']))
                    if all(map(math.isfinite, posicion)):
                        self.posiciones[objetivo] = posicion

            marca = detecciones.get(self.robot_id)
            if marca is None:
                self.robot = None
                return

            x, y = float(marca['x']), float(marca['y'])
            rumbo = float(marca['heading_rad'])
            if not all(map(math.isfinite, (x, y, rumbo))):
                raise ValueError('pose visual inválida')
            self.robot = (x, y, rumbo)
            self.ultima_lectura = time.monotonic()
        except (ValueError, KeyError, TypeError) as error:
            self.robot = None
            self.get_logger().warning(f'Detección inválida: {error}', throttle_duration_sec=2.0)

    def parar(self):
        self.pub_velocidad.publish(Twist())

    def esperar(self, motivo):
        self.parar()
        self.avanzando = False
        self.ultimo_avance = None
        if self.estado != motivo:
            self.get_logger().warning(motivo)
            self.estado = motivo

    def controlar(self):
        if self.completada or self.abortada:
            return

        ahora = time.monotonic()
        if not self.recibio_imagen:
            self.esperar(f'Esperando mensajes en {self.suscripcion.topic_name}.')
            return
        if self.robot is None or ahora - self.ultima_lectura > self.timeout:
            self.esperar(f'Sin detección reciente del ArUco {self.robot_id}. Robot parado.')
            return

        x, y, rumbo = self.robot
        if 'centro' not in self.posiciones:
            self.posiciones['centro'] = (x, y)

        objetivo = self.ruta[self.indice]
        if objetivo not in self.posiciones:
            self.esperar(f'Esperando detección inicial del ArUco {objetivo}.')
            return

        destino_x, destino_y = self.posiciones[objetivo]
        dx, dy = destino_x - x, destino_y - y
        distancia = math.hypot(dx, dy)
        if distancia <= self.tolerancia:
            self.parar()
            self.get_logger().info(f'{objetivo}: ALCANZADO (error {distancia:.1f} px)')
            self.indice += 1
            self.avanzando = False
            self.distancia_referencia = math.inf
            self.tiempo_sin_progreso = 0.0
            self.ultimo_avance = None
            self.ultimo_log = 0.0
            if self.indice == len(self.ruta):
                self.completada = True
                self.get_logger().info('MISIÓN VISUAL COMPLETADA')
            return

        # En la imagen Y crece hacia abajo, así que el giro físico invierte el signo.
        diferencia = rumbo - math.atan2(dy, dx)
        error_angular = math.atan2(math.sin(diferencia), math.cos(diferencia))
        limite = 0.35 if self.avanzando else 0.18
        self.avanzando = abs(error_angular) < limite

        velocidad = Twist()
        velocidad.angular.z = max(-0.5, min(0.5, 1.4 * error_angular))
        if self.avanzando:
            if distancia <= self.distancia_referencia - 5.0:
                self.distancia_referencia = distancia
                self.tiempo_sin_progreso = 0.0
            elif self.ultimo_avance is not None:
                self.tiempo_sin_progreso += ahora - self.ultimo_avance
            if distancia > self.distancia_referencia + 20.0 or self.tiempo_sin_progreso >= 5.0:
                self.parar()
                self.abortada = True
                self.get_logger().error(
                    f'{objetivo}: el robot no se acerca (error {distancia:.1f} px). '
                    'Misión interrumpida. Verifica la flecha con teleop.'
                )
                return
            self.ultimo_avance = ahora
            velocidad.linear.x = min(0.08, 0.002 * distancia) * math.cos(error_angular)
        else:
            self.ultimo_avance = None
        self.pub_velocidad.publish(velocidad)
        self.estado = ''

        if ahora - self.ultimo_log >= 0.5:
            maniobra = 'avance' if self.avanzando else 'giro'
            self.get_logger().info(
                f'{objetivo}: error={distancia:.1f} px, '
                f'rumbo={math.degrees(error_angular):+.1f}°, {maniobra}'
            )
            self.ultimo_log = ahora


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = NavegacionVisual()
    try:
        # spin_once permite salir tras publicar la parada al completar la misión.
        while not nodo.completada and not nodo.abortada:
            rclpy.spin_once(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            nodo.parar()
        except KeyboardInterrupt:
            pass
        try:
            nodo.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.shutdown()


if __name__ == '__main__':
    main()
