# PRII3 - Grupo 03
Workspace ROS 2 del grupo 03. Contiene las prácticas de **Turtlesim (Sprint 1)** y **movimiento y evitación de obstáculos del TurtleBot3 en Gazebo (Sprint 2)**.

## 1. Requisitos

- Ubuntu 22.04 y ROS 2 Humble.
- Python 3, `colcon` y los paquetes ROS 2 `rclpy`, `geometry_msgs`, `sensor_msgs`, `nav_msgs` y `std_srvs`.
- Simulador Gazebo Classic con `turtlebot3_gazebo` instalado.
- Modelo del robot: TurtleBot3 **Burger**.


## 2. Compilar
Desde una terminal:

```bash
source /opt/ros/humble/setup.bash
cd ~/g03_prii3_ws
colcon build --symlink-install
source install/setup.bash
```

Comprobar los programas disponibles del paquete de simulación:
```bash
ros2 pkg executables g03_prii3_move_turtlebot
```

## 3. Sprint 1 — Turtlesim

### Lanzar Turtlesim
```bash
source /opt/ros/humble/setup.bash
source ~/g03_prii3_ws/install/setup.bash
ros2 launch g03_prii3_turtlesim turtlesim_g03.launch.py
```

## Servicios
Ejecutarlos desde otra terminal que tenga cargado el entorno:

# Pausar:
```bash
ros2 service call /g03/pause std_srvs/srv/Trigger "{}"
```

# Reanudar:
```bash
ros2 service call /g03/resume std_srvs/srv/Trigger "{}"
```

# Reiniciar:
```bash
ros2 service call /g03/restart std_srvs/srv/Trigger "{}"
```

## 4. Sprint 2 — TurtleBot3 en Gazebo

### 4.1. Iniciar el simulador (Terminal 1)
```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo empty_world.launch.py
```

Se puede comprobar la disponibilidad de los tópicos desde otra terminal:
```bash
ros2 topic list -t | grep -E '/cmd_vel|/scan|/odom'
```

Tópicos empleados:

| Tópico | Tipo | Uso |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Velocidades de movimiento |
| `/scan` | `sensor_msgs/msg/LaserScan` | Distancias medidas por el LiDAR |
| `/odom` | `nav_msgs/msg/Odometry` | Posición y orientación estimadas |

### 4.2. Demostración 1: dibujar el número 3
**Terminal 2:**
```bash
source ~/g03_prii3_ws/install/setup.bash
ros2 run g03_prii3_move_turtlebot draw_number --ros-args -p use_sim_time:=true
```
El programa arranca **pausado** y espera una orden de reanudación.

**Terminal 3:**
```bash
source ~/g03_prii3_ws/install/setup.bash

# Iniciar el dibujo
ros2 service call /g03/resume std_srvs/srv/Trigger "{}"

# Pausar el dibujo
ros2 service call /g03/pause std_srvs/srv/Trigger "{}"

# Continuar desde donde se pausó
ros2 service call /g03/resume std_srvs/srv/Trigger "{}"

# Reiniciar la secuencia (queda pausada)
ros2 service call /g03/restart std_srvs/srv/Trigger "{}"

# Volver a iniciarla tras reiniciar
ros2 service call /g03/resume std_srvs/srv/Trigger "{}"
```

### 4.3. Preparar el obstáculo de Gazebo
**Terminal libre — insertar cubo de 50 cm:**
```bash
ros2 run gazebo_ros spawn_entity.py \
  -file ~/g03_prii3_ws/src/g03_prii3_move_turtlebot/models/cubo.sdf \
  -entity cubo \
  -x 0.45 -y -0.30 -z 0.25
```
### 4.4. Demostración B: detección y parada automática con LiDAR
```bash
source ~/g03_prii3_ws/install/setup.bash
ros2 run g03_prii3_move_turtlebot obstacle_avoidance --ros-args -p use_sim_time:=true
```


### 4.5. Demostración C: esquivar un cubo y completar el recorrido
```bash
source ~/g03_prii3_ws/install/setup.bash
ros2 run g03_prii3_move_turtlebot obstacle_esquivar --ros-args -p use_sim_time:=true
```
## Sprint 4 — recorrido ArUco del tablero Eurobot

El paquete `eurobot_gazebo` incluye detección cenital con `DICT_4X4_100`,
navegación por Nav2 usando odometría y navegación visual para el Robot 3.
La ruta es **centro inicial → 20 → 21 → 22 → 23 → centro inicial**. El
launch único es `sprint4.launch.py`; por seguridad, el controlador queda
desarmado si no se indica `arm:=true`.

### Instalación y compilación

```bash
source /opt/ros/humble/setup.bash
cd ~/g03_prii3_ws
colcon build --packages-select eurobot_gazebo
source install/setup.bash
```

Requiere ROS 2 Humble, `gazebo_ros`, `turtlebot3_gazebo`, Nav2, `cv_bridge`,
OpenCV con `cv2.aruco` y las dependencias ROS declaradas en
`src/eurobot_gazebo/package.xml`.

### Simulación

Ejecución headless; elimina `gui:=false` para abrir Gazebo:

```bash
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=sim modo:=vision arm:=true gui:=false
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=sim modo:=odometria arm:=true gui:=false
```

Arranca **una sola modalidad por sesión** para evitar dos controladores sobre
`cmd_vel`. La cámara cenital simulada captura a 1280×720, a 3 m de altura y
con FOV horizontal de 1,2 rad. Su yaw de 90° alinea el eje largo del tablero
con el ancho de imagen y mantiene los cuatro objetivos dentro del encuadre.
Esta orientación solo modifica Gazebo; no altera la calibración de la cámara
física.

### Robot real

El equipo debe tener previamente activo el driver del robot y la cámara USB
cenital. El paquete no contiene un driver para Robot 3 ni un lanzador para la
cámara física. Confirma su tópico con `ros2 topic list -t`; el valor esperado
por defecto es `/overhead_camera/image_raw`.

Los dos modos reales se pueden comprobar sin movimiento con `arm:=false`:

```bash
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=real modo:=vision camera_topic:=/overhead_camera/image_raw arm:=false
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=real modo:=odometria arm:=false
```

El segundo inicia Nav2, pero sus servidores no se activan hasta que el robot
publique odometría/TF; esta validación estática no requiere ni acciona hardware.

Ese comando deja la navegación desarmada. Para inspeccionar detecciones usa
los comandos `ros2 topic echo` de abajo; después detén la sesión con Ctrl+C.
Tras verificar cámara, detecciones, namespace, driver y paro físico, reinicia
con el armado explícito:

```bash
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=real modo:=vision arm:=true
```

Para odometría real hace falta que el robot publique odometría/TF y que exista
una localización válida `map → odom`. El launch omite deliberadamente la
transformación fija de simulación en modo real; debe proporcionar esa TF un
localizador externo antes de armar la misión:

```bash
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=real modo:=odometria
```

### Tópicos y formato de detección

| Tópico | Tipo | Contenido |
| --- | --- | --- |
| `/overhead_camera/image_raw` | `sensor_msgs/msg/Image` | Imagen cenital de entrada |
| `/overhead_camera/aruco_20` … `/aruco_23`, `/aruco_59` | `std_msgs/msg/String` | JSON por marcador: `id`, `x`, `y`, `u`, `v`, `yaw` |
| `/overhead_camera/visual_detections` | `std_msgs/msg/String` | JSON agregado de los marcadores visibles |
| `/robot3/cmd_vel` | `geometry_msgs/msg/Twist` | Comando del controlador cuando `namespace:=robot3` |
| `/robot3/odom` | `nav_msgs/msg/Odometry` | Odometría del robot (según el driver) |

Las coordenadas `x`, `y`, `u`, `v` del detector son centros en píxeles;
`yaw` es el rumbo del marcador del robot en los ejes de imagen. El controlador
visual usa la geometría relativa de los cuatro marcadores para obtener los
ejes del tablero y `OFFSET_PX` para compensar el centro del chasis. La
calibración debe corresponder a la cámara, montaje y tablero actuales.

Para observar mensajes sin armar el movimiento:

```bash
ros2 topic echo /overhead_camera/aruco_59
ros2 topic echo /overhead_camera/visual_detections
ros2 topic hz /overhead_camera/image_raw
ros2 topic info /robot3/cmd_vel --verbose
```

### Argumentos principales del launch

`entorno` (`sim` o `real`), `modo` (`vision` u `odometria`), `namespace`
(`robot3`), `robot_id` (`59`), `camera_topic`, `front_edge`, `gui` y `arm`
(`false` por defecto). El índice `front_edge` debe seleccionarse según el
borde del ArUco que apunta al frente del chasis.

Detén con **Ctrl+C** y confirma que cesan los publicadores de velocidad.
Mantén el paro físico disponible durante cualquier prueba con ruedas en el
suelo. No ejecutes teleop, Nav2 y navegación visual al mismo tiempo.

### Pruebas y estado

Las pruebas con imágenes sintéticas cubren detección de IDs, movimiento y
desaparición de marcadores, formato JSON, geometría, rumbo, límites de
velocidad, paradas por pérdida de detección y orden de la ruta. Se ejecutan
con:

```bash
colcon test --packages-select eurobot_gazebo --python-testing pytest --pytest-args -q
colcon test-result --test-result-base build/eurobot_gazebo --verbose
```

En esta sesión pasaron los 22 tests del paquete y `rosdep check` confirmó las
dependencias. Con Gazebo headless y master aislado, el robot se spawneó y la
cámara simulada detectó los IDs 20–23 y 59. Los modelos objetivo llevan un
margen blanco de 2,5 cm; sin esa zona, OpenCV no decodificaba sus patrones.
Desde el launch definitivo, odometría completó tres veces el recorrido. Tras
reorientar solo la cámara de Gazebo, visión también completó tres veces centro
→ 20 → 21 → 22 → 23 → centro; los errores visuales finales fueron 9,6 cm,
7,9 cm y 9,2 cm. Tres capturas rosbag2 confirmaron el último mando visual como
`linear.x=0.0`, `angular.z=0.0`. Los modos reales se iniciaron desarmados; la
navegación real por odometría requiere Nav2 y TF válidos.

## 5. Sprint 4 — Navegación autónoma con ArUco en Eurobot

En este sprint se implementa un sistema de navegación autónoma para el **Robot 3 (ArUco 59)**, utilizando ROS 2 Humble, Gazebo, Nav2 y visión artificial mediante marcadores ArUco.

El objetivo es realizar el siguiente recorrido:

**Centro inicial → ArUco 20 → ArUco 21 → ArUco 22 → ArUco 23 → Centro inicial.**

Se han desarrollado tres funcionalidades principales:

- **Detección ArUco:** identificación y publicación de las coordenadas de los marcadores mediante una cámara cenital.
- **Navegación por odometría:** desplazamiento autónomo utilizando Nav2, un mapa y la posición estimada del robot.
- **Navegación por visión:** desplazamiento utilizando las posiciones de los marcadores detectados por la cámara cenital.

Las tres funcionalidades se integran en el paquete `eurobot_gazebo` y se ejecutan mediante un único archivo launch: `sprint4.launch.py`.

### 5.1. Requisitos

- Ubuntu 22.04 y ROS 2 Humble.
- Python 3 y OpenCV con soporte ArUco (`cv2.aruco`).
- Gazebo Classic y `gazebo_ros`.
- Navigation2 (Nav2).
- `cv_bridge` y dependencias declaradas en `package.xml`.
- Cámara cenital USB y driver del robot para las pruebas físicas.

Se utiliza el diccionario **DICT_4X4_100** de OpenCV.

### 5.2. Compilación

Desde la raíz del workspace:

```bash
source /opt/ros/humble/setup.bash
cd ~/g03_prii3_ws

colcon build --packages-select eurobot_gazebo

source install/setup.bash
```

### 5.3. Navegación en simulación

El Sprint 4 permite ejecutar dos modalidades de navegación en Gazebo.

**Navegación mediante odometría:**

```bash
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=sim modo:=odometria arm:=true gui:=false
```

**Navegación mediante visión:**

```bash
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=sim modo:=vision arm:=true gui:=false
```

El parámetro `gui:=false` permite ejecutar la simulación sin interfaz gráfica. Puede omitirse para utilizar el valor predeterminado del launch.

**Importante:** ejecutar una sola modalidad de navegación cada vez para evitar conflictos entre controladores.

### 5.4. Navegación con el robot real

Antes de ejecutar las pruebas físicas, deben estar funcionando el driver del robot, la cámara cenital y la comunicación ROS 2.

Inicialmente se recomienda ejecutar los controladores sin movimiento mediante `arm:=false`.

**Navegación por visión:**

```bash
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=real modo:=vision camera_topic:=/overhead_camera/image_raw arm:=false
```

**Navegación por odometría:**

```bash
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=real modo:=odometria arm:=false
```

Una vez comprobados los sensores, las comunicaciones, la odometría y las condiciones de seguridad, se puede activar el movimiento mediante `arm:=true`.

Para la navegación por odometría real es necesario disponer de transformaciones TF válidas, incluyendo `map → odom → base_link`.

El parámetro `arm:=false` se utiliza por seguridad para evitar movimientos durante las comprobaciones iniciales.

### 5.5. Detección de marcadores ArUco

La cámara cenital identifica los cuatro marcadores del tablero y el marcador correspondiente al robot:

| ID ArUco | Función |
|---|---|
| 20 | Objetivo 1 |
| 21 | Objetivo 2 |
| 22 | Objetivo 3 |
| 23 | Objetivo 4 |
| 59 | Identificación del Robot 3 |

El detector publica las coordenadas y los identificadores mediante tópicos ROS 2.

Para comprobar las detecciones:

```bash
ros2 topic echo /overhead_camera/aruco_20
ros2 topic echo /overhead_camera/aruco_21
ros2 topic echo /overhead_camera/aruco_22
ros2 topic echo /overhead_camera/aruco_23
ros2 topic echo /overhead_camera/aruco_59
```

También se puede consultar la información conjunta:

```bash
ros2 topic echo /overhead_camera/visual_detections
```

Para comprobar la frecuencia de publicación de la cámara:

```bash
ros2 topic hz /overhead_camera/image_raw
```

Los marcadores se detectan en tiempo real y sus coordenadas se actualizan cuando cambian de posición. Cuando un marcador deja de detectarse, deja de aparecer en las detecciones vigentes.

### 5.6. Control y seguridad

Los controladores publican comandos de velocidad mediante el tópico:

```text
/robot3/cmd_vel
```

Se utiliza el mensaje `geometry_msgs/msg/Twist` para controlar la velocidad lineal y angular.

El sistema incorpora:

- Limitación de velocidades.
- Control de orientación hacia cada objetivo.
- Cambio automático entre marcadores.
- Regreso al centro inicial.
- Parada automática al finalizar el recorrido.
- Watchdog para detener el robot si pierde la detección visual.
- Parámetro `arm` para controlar la activación del movimiento.

Para detener la ejecución se utiliza `Ctrl+C`.

Durante las pruebas físicas debe mantenerse disponible el paro de emergencia y evitar ejecutar varios controladores sobre el mismo robot.

### 5.7. Resultados obtenidos

Se realizaron pruebas de navegación en simulación mediante Gazebo.

**Navegación por odometría:**

- Tres recorridos completos.
- Visita ordenada a los cuatro marcadores.
- Regreso al centro inicial.
- Parada final confirmada.

**Navegación por visión:**

- Tres recorridos completos.
- Detección de los cinco marcadores ArUco.
- Navegación autónoma hasta los cuatro objetivos.
- Regreso al centro inicial.
- Parada final confirmada mediante rosbag2.

Los errores finales de posicionamiento visual fueron:

| Prueba | Error final |
|---|---:|
| 1 | 9,6 cm |
| 2 | 7,9 cm |
| 3 | 9,2 cm |
| **Media** | **8,9 cm** |

En las tres pruebas se comprobó que la velocidad final publicada era:

```text
linear.x = 0.0
angular.z = 0.0
```

Además, se ejecutaron **22 pruebas automáticas del paquete `eurobot_gazebo`, todas superadas**.

**Estado de validación:** las pruebas de navegación en simulación están completadas. La navegación con el robot físico requiere la validación de la cámara, la odometría, las transformaciones TF y los recorridos completos.

### 5.8. Pruebas automáticas

Para ejecutar los tests del paquete:

```bash
cd ~/g03_prii3_ws
source /opt/ros/humble/setup.bash

colcon test --packages-select eurobot_gazebo --python-testing pytest --pytest-args -q

colcon test-result --test-result-base build/eurobot_gazebo --verbose
```