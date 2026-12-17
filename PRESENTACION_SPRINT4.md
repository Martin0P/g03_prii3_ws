# Presentación técnica — Sprint 4 PRII3

## 1. Objetivos

Integrar la detección cenital de los marcadores 20–23 y del Robot 3 (ID 59),
realizar el recorrido completo en orden y preparar dos estrategias de
navegación: Nav2 con odometría y control visual con cámara cenital.

## 2. Arquitectura ROS 2

```mermaid
flowchart LR
  Cam[Cámara cenital] -->|sensor_msgs/Image| Detector[detect_aruco_cenital]
  Detector -->|String JSON por ID| Topics[/overhead_camera/aruco_ID]
  Detector -->|JSON agregado| All[/overhead_camera/visual_detections]
  Topics --> Visual[navegacion_visual_real_suave]
  Visual -->|Twist| Cmd[/robot3/cmd_vel]
  Odom[/robot3/odom + TF] --> Nav2[Nav2]
  Nav2 --> Mission[navegacion_odometria]
  Mission -->|NavigateToPose| Nav2
```

Se ejecuta una modalidad por sesión para evitar que dos controladores compitan
por el tópico de velocidad. El launch único es `eurobot_gazebo/sprint4.launch.py`.

## 3. Detección ArUco

El detector usa `DICT_4X4_100`, publica un JSON por marcador visible en
`/overhead_camera/aruco_<ID>` y mantiene el JSON agregado de
`/overhead_camera/visual_detections`. Los mensajes individuales contienen
`id`, `x`, `y`, `u`, `v` y `yaw`; los centros son píxeles. Al desaparecer un
marcador, deja de publicar en su tópico individual.

## 4. Navegación por odometría

El nodo de misión envía objetivos `NavigateToPose` en el frame `map` y espera
el resultado de cada acción antes de avanzar. La ruta corregida es
centro → 20 → 21 → 22 → 23 → centro. En simulación se usa la TF fija
`map → odom` existente; en robot real se requiere una localización externa
que proporcione esa transformación.

## 5. Navegación por visión

`navegacion_visual_real_suave.py` completó en Gazebo tres veces el recorrido
centro → 20 → 21 → 22 → 23 → centro desde el launch único. Los errores finales
fueron 9,6 cm, 7,9 cm y 9,2 cm. El controlador interpreta el JSON individual
del detector, transforma vectores de píxeles con los cuatro marcadores y
compensa el centro del chasis mediante `OFFSET_PX`. Limita velocidad y
aceleración, y el watchdog detiene el robot cuando pierde detecciones. En las
tres bolsas rosbag2, el último mando fue `linear.x=0.0` y `angular.z=0.0`.

## 6. Integración simulada y real

En simulación el mundo incorpora marcadores ArUco 20–23 en las coordenadas
documentadas del tablero, con placas blancas de 2,5 cm de margen. La cámara
cenital (1280×720, altura 3 m, FOV horizontal 1,2 rad) se giró 90° en Gazebo
para encuadrar el eje largo del tablero en la dimensión ancha de la imagen.
Así se mantiene visible el marcador 59 durante el retorno. Este ajuste es
exclusivo del mundo simulado. En real, el paquete espera que el driver y el
nodo de cámara estén activos; ninguno de esos drivers está incluido.

## 7. Launch único

```bash
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=sim modo:=vision arm:=true
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=sim modo:=odometria arm:=true
```

En real se usa `entorno:=real`; el controlador está desarmado por defecto y
se debe indicar `arm:=true` únicamente después de verificar cámara, driver,
namespace, TF y parada de emergencia.

## 8. Resultados de pruebas

- `colcon build` del workspace: completado para 7 paquetes.
- Tests del paquete Eurobot: 22 pasaron, usando imágenes ArUco sintéticas y
  pruebas unitarias de geometría, control y ruta.
- `rosdep check` del paquete Eurobot: dependencias satisfechas.
- Gazebo headless desarmado: spawn correcto y detector observó los cinco IDs
  tras añadir el margen blanco a los modelos. El frame se revisó y los cuatro
  objetivos se decodifican también fuera de línea.
- Suite completa: encontró fallos de estilo preexistentes en cuatro paquetes
  Sprint 2/3; no se modificaron esos módulos ajenos al Sprint 4.
- Navegación por odometría: tres recorridos completos desde el launch único.
- Navegación visual: tres recorridos completos; errores finales 9,6 cm,
  7,9 cm y 9,2 cm; rosbag2 confirma velocidad cero al terminar.
- No se ha ejecutado una prueba física; esa fase sigue pendiente.

## 9. Problemas encontrados y correcciones

1. El detector y la navegación suave utilizaban formatos incompatibles. Se
   unificó el mensaje individual JSON sin retirar el tópico agregado.
2. No había ejecutables registrados en `setup.py`; ahora se instalan con
   `ros2 run` y los invoca el launch.
3. La ruta por odometría visitaba 23 antes que 22. Se cambió al orden oficial.
4. Los marcadores 20–23 se veían, pero no se decodificaban por falta de zona
   blanca. Se añadió el margen blanco y Gazebo confirmó los cinco IDs.
5. El controlador visual ahora convierte los ejes de imagen al tablero,
   valida datos finitos y para ante detecciones antiguas.
6. Ambos controladores requieren armado explícito para publicar una misión.

## 10. Conclusiones y guion de demostración

La implementación está compilada y las 22 pruebas del paquete pasan. Ambos
modos completaron tres veces el recorrido en simulación. La prueba física
sigue pendiente; no se presenta como validada.

Guion breve:

1. Mostrar `ros2 topic list -t` y la imagen de cámara.
2. Ejecutar `ros2 topic echo /overhead_camera/aruco_59` y enseñar la
   actualización de coordenadas.
3. Explicar el diagrama y las diferencias entre odometría y visión.
4. Revisar salida de velocidad, parada por pérdida de detección y recorrido.
5. Presentar las tres ejecuciones de ambos modos y separar esos resultados
   de las pruebas físicas que siguen pendientes.
