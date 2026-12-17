import json
import math

import cv2
import numpy as np
import pytest
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from detect_aruco_cenital import detectar_en_imagen, serializar_deteccion
from navegacion_odometria import crear_ruta
from navegacion_visual_real_suave import (
    NavegacionVisualReal,
    avanzar_ruta,
    angulo_pixel_a_tablero,
    crear_ruta_visual,
    error_visual,
    limitar_cambio,
    normalizar_angulo,
    pixel_vector_a_tablero,
    velocidades_proporcionales,
)


class PublicadorFalso:
    def __init__(self):
        self.mensajes = []

    def publish(self, mensaje):
        self.mensajes.append(mensaje)


class LoggerFalso:
    def info(self, *args, **kwargs):
        pass

    def warning(self, *args, **kwargs):
        pass

    def error(self, *args, **kwargs):
        pass


def controlador_falso(now=10.0):
    node = object.__new__(NavegacionVisualReal)
    node.armed = True
    node.finalizado = False
    node.objetivos = [20, 21, 22, 23]
    node.ruta = crear_ruta_visual(node.objetivos)
    node.indice_objetivo = 0
    node.posiciones_aruco = {}
    node.ultima_deteccion_objetivo = {}
    node.robot_uv = (400.0, 100.0)
    node.yaw_imagen = math.pi
    node.centro_inicial = (400.0, 100.0)
    node.ultima_deteccion = now
    node.timeout_deteccion = 0.5
    node.timeout_objetivos = 1.0
    node.tolerancia_px = {20: 15.0, 21: 8.0, 22: 15.0, 23: 25.0}
    node.inicio_confirmacion = None
    node.distancia_llegada_centro = 0.10
    node.angulo_entrada = math.radians(8)
    node.angulo_salida = math.radians(18)
    node.avanzando = False
    node.k_v = 0.4
    node.k_w = 1.2
    node.velocidad_max = 0.30
    node.giro_max = 0.35
    node.aceleracion_lineal = 0.15
    node.aceleracion_angular = 0.70
    node.ultimo_mando = Twist()
    node.instante_mando = now - 0.1
    node.offset_yaw = 0.0
    node.pub_vel = PublicadorFalso()
    node.get_logger = lambda: LoggerFalso()
    node.suscripciones = []
    return node


def posiciones_tablero():
    return {20: (100.0, 100.0), 21: (1000.0, 100.0),
            22: (100.0, 500.0), 23: (1000.0, 500.0)}


def imagen_marcadores(specs):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    image = np.full((480, 640, 3), 255, dtype=np.uint8)
    size = 100
    for marker_id, (cx, cy) in specs.items():
        marker = cv2.aruco.drawMarker(dictionary, marker_id, size)
        x0, y0 = int(cx - size / 2), int(cy - size / 2)
        image[y0:y0 + size, x0:x0 + size] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
    return dictionary, image


def run_detection(specs, robot_id=59):
    dictionary, image = imagen_marcadores(specs)
    if hasattr(cv2.aruco, 'DetectorParameters'):
        params = cv2.aruco.DetectorParameters()
    else:
        params = cv2.aruco.DetectorParameters_create()
    detector = cv2.aruco.ArucoDetector(dictionary, params) if hasattr(
        cv2.aruco, 'ArucoDetector') else None
    _, found = detectar_en_imagen(
        image, dictionary, 3, robot_id,
        detector=detector, parametros=params)
    return found


def test_synthetic_camera_detects_all_five_ids():
    found = run_detection({20: (100, 100), 21: (300, 100), 22: (500, 100),
                           23: (200, 300), 59: (450, 320)})
    assert set(found) == {20, 21, 22, 23, 59}
    assert 'yaw' in found[59]


def test_detector_reports_moving_marker_coordinates():
    before = run_detection({20: (150, 150)})[20]
    after = run_detection({20: (400, 300)})[20]
    assert after['u'] > before['u'] + 100
    assert after['v'] > before['v'] + 100


def test_detector_omits_marker_after_disappearance():
    found = run_detection({21: (300, 240)})
    assert 20 not in found
    assert set(found) == {21}


def test_individual_topic_message_has_controller_schema():
    payload = json.loads(serializar_deteccion(59, {
        'x': 10, 'y': 20, 'u': 10, 'v': 20, 'yaw': -math.pi,
    }))
    assert set(payload) == {'id', 'x', 'y', 'u', 'v', 'yaw'}
    assert payload['id'] == 59


def test_detector_rejects_nonfinite_coordinates():
    with pytest.raises(ValueError):
        serializar_deteccion(20, {'x': math.inf, 'y': 0, 'u': 0, 'v': 0})


def test_pixel_transform_maps_axes_to_board_metres():
    marks = posiciones_tablero()
    assert pixel_vector_a_tablero(900, 0, marks) == pytest.approx((1.8, 0.0))
    assert pixel_vector_a_tablero(0, -400, marks) == pytest.approx((0.0, 0.8))


def test_target_offset_is_included_in_arrival_error():
    marks = posiciones_tablero()
    dx, dy, error = error_visual(20, (152.2, 54.9), marks)
    assert error == pytest.approx(0.0, abs=1e-8)
    assert (dx, dy) == pytest.approx((0.0, 0.0), abs=1e-8)


def test_pixel_heading_is_converted_to_board_heading():
    marks = posiciones_tablero()
    assert angulo_pixel_a_tablero(0.0, marks) == pytest.approx(0.0)
    assert angulo_pixel_a_tablero(-math.pi / 2, marks) == pytest.approx(math.pi / 2)


def test_invalid_board_geometry_fails_closed():
    marks = {20: (1, 1), 21: (1, 1), 22: (1, 1), 23: (1, 1)}
    with pytest.raises(ValueError):
        pixel_vector_a_tablero(1, 1, marks)


def test_visual_controller_waits_for_all_targets_and_stops():
    node = controlador_falso()
    node.navegar()
    assert len(node.pub_vel.mensajes) == 1
    assert node.pub_vel.mensajes[-1].linear.x == 0.0


def test_visual_controller_waits_for_robot_pose_and_stops():
    node = controlador_falso()
    node.posiciones_aruco = posiciones_tablero()
    node.ultima_deteccion_objetivo = {i: 10.0 for i in node.objetivos}
    node.robot_uv = None
    node.navegar()
    assert node.pub_vel.mensajes[-1].linear.x == 0.0


def test_visual_controller_generates_acceleration_limited_motion(monkeypatch):
    import navegacion_visual_real_suave as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: 10.0)
    node = controlador_falso()
    node.avanzando = True
    node.posiciones_aruco = posiciones_tablero()
    node.ultima_deteccion_objetivo = {i: 10.0 for i in node.objetivos}
    node.navegar()
    command = node.pub_vel.mensajes[-1]
    assert 0.0 < command.linear.x <= 0.015 + 1e-9
    assert abs(command.angular.z) <= 0.07 + 1e-9


def test_controller_stops_when_robot_detection_is_lost(monkeypatch):
    import navegacion_visual_real_suave as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: 10.0)
    node = controlador_falso()
    node.posiciones_aruco = posiciones_tablero()
    node.ultima_deteccion_objetivo = {i: 10.0 for i in node.objetivos}
    node.ultima_deteccion = 9.0
    node.navegar()
    assert node.pub_vel.mensajes[-1].linear.x == 0.0
    assert node.pub_vel.mensajes[-1].angular.z == 0.0


def test_controller_stops_when_target_detections_are_stale(monkeypatch):
    import navegacion_visual_real_suave as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: 10.0)
    node = controlador_falso()
    node.posiciones_aruco = posiciones_tablero()
    node.ultima_deteccion_objetivo = {20: 8.0, 21: 10.0, 22: 10.0, 23: 10.0}
    node.navegar()
    assert node.pub_vel.mensajes[-1].linear.x == 0.0


def test_visual_route_advances_20_21_22_23_center_without_overrun():
    route = crear_ruta_visual([20, 21, 22, 23])
    assert route == [20, 21, 22, 23, 'centro']
    index = 0
    observed = []
    for _ in route:
        observed.append(route[index])
        index, done = avanzar_ruta(index, len(route))
    assert observed == [20, 21, 22, 23, 'centro']
    assert done is True
    assert avanzar_ruta(index, len(route)) == (len(route), True)


def test_proportional_control_respects_velocity_limits():
    linear, angular = velocidades_proporcionales(100.0, math.pi, True)
    assert 0.0 <= linear <= 0.30
    assert abs(angular) <= 0.35


def test_acceleration_limiter_cannot_exceed_requested_step():
    assert limitar_cambio(0.0, 0.30, 0.015) == pytest.approx(0.015)
    assert limitar_cambio(0.30, 0.0, 0.015) == pytest.approx(0.285)


def test_angles_near_pi_use_shortest_turn():
    error = normalizar_angulo((-math.pi + 0.01) - (math.pi - 0.01))
    assert error == pytest.approx(0.02)
    assert abs(error) < 0.05


def test_odometry_route_visits_required_order_and_returns_center():
    route = crear_ruta()
    assert [item[0] for item in route] == [
        'Centro inicial', 'ArUco 20', 'ArUco 21', 'ArUco 22',
        'ArUco 23', 'Centro final',
    ]
    assert route[0][1:3] == route[-1][1:3]


def test_invalid_visual_message_does_not_update_robot_state():
    node = controlador_falso()
    original = node.robot_uv
    node.callback_aruco(String(data='{"id":59,"x":NaN,"y":0,"u":0,"v":0,"yaw":0}'))
    assert node.robot_uv == original


def test_disarmed_visual_controller_publishes_zero(monkeypatch):
    import navegacion_visual_real_suave as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: 10.0)
    node = controlador_falso()
    node.armed = False
    node.navegar()
    assert node.pub_vel.mensajes[-1].linear.x == 0.0
    assert node.pub_vel.mensajes[-1].angular.z == 0.0


def test_completed_visual_controller_republishes_zero(monkeypatch):
    import navegacion_visual_real_suave as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: 10.0)
    node = controlador_falso()
    node.finalizado = True
    node.navegar()
    assert node.pub_vel.mensajes[-1].linear.x == 0.0
    assert node.pub_vel.mensajes[-1].angular.z == 0.0
