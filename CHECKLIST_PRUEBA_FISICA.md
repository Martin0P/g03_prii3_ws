# Checklist de prueba física pendiente

Solo contiene tareas que requieren Robot 3, cámara cenital o red ROS accesible.
Configura el mismo `ROS_DOMAIN_ID` en computador, cámara y robot.

## Resultados simulados que no requieren repetir en el robot

- **Odometría:** recorrido completo desde `sprint4.launch.py`: centro → 20 →
  21 → 22 → 23 → centro; Nav2 informó objetivo alcanzado en todos los tramos
  y el nodo imprimió `MISION COMPLETADA`.
- **Visión:** tras girar 90° la cámara cenital simulada, el launch completó
  centro → 20 → 21 → 22 → 23 → centro tres veces. Errores finales: 9,6 cm,
  7,9 cm y 9,2 cm. La causa anterior fue el FOV vertical de unos 2,3 m,
  insuficiente para el eje de 3 m del tablero. La cámara física no se modificó.
- Los modos reales de launch se iniciaron con `arm:=false`; no hubo movimiento
  físico. Nav2 necesita la TF `odom → base_link` antes de activarse en el modo
  real de odometría.
- En rosbag2, las tres ejecuciones visuales acabaron con
  `linear.x=0.0`, `angular.z=0.0`; odometría sim también confirmó cero final.
  Verificar el cero tras cada recorrido físico. Mantener el paro físico
  disponible.

## 1. Comunicación con Robot 3

```bash
source /opt/ros/humble/setup.bash
source ~/g03_prii3_ws/install/setup.bash
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
ros2 node list
ros2 topic list -t
ros2 topic info /robot3/cmd_vel --verbose
```

**Esperado:** driver de Robot 3 visible, `geometry_msgs/msg/Twist` y un único
publicador de control cuando la misión esté activa. Si no aparece, confirma
dominio, conectividad y estado del driver; no armes la misión.

## 2. Driver, batería y parada

Confirma alimentación, batería, conexión y que el paro físico está accesible.
Localiza el comando oficial de arranque/teleop del driver del laboratorio:
no está incluido en el workspace, así que no hay un comando de driver verificable
que pueda documentarse aquí.

**Esperado:** el driver publica odometría y recibe `/robot3/cmd_vel`. Si falla,
no sigas con movimiento autónomo; revisa mensajes del driver y conexiones.

## 3. Cámara cenital y detección

```bash
ros2 topic info /overhead_camera/image_raw --verbose
ros2 topic hz /overhead_camera/image_raw
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=real modo:=vision
```

En otra terminal:

```bash
ros2 topic echo /overhead_camera/aruco_59
ros2 topic echo /overhead_camera/aruco_20
ros2 topic echo /overhead_camera/aruco_21
ros2 topic echo /overhead_camera/aruco_22
ros2 topic echo /overhead_camera/aruco_23
```

**Esperado:** JSON con ID, píxeles finitos, rumbo para 59 y actualización
continua. Si no hay datos, confirma `camera_topic`, diccionario 4x4, enfoque,
iluminación y visibilidad de los cinco marcadores. Cambia `front_edge` solo tras
verificar el borde físico del marcador del robot.

Comprueba también los límites reales de la imagen: en Gazebo el FOV vertical
cubría unos 2,3 m y recortaba el eje de 3 m hasta que se reorientó la cámara
simulada. Mide encuadre y visibilidad del 59 en los cuatro extremos y en el
centro con la cámara física; no copies el yaw de Gazebo sin medir el montaje.

## 4. Movimiento manual supervisado

Usa únicamente el teleop aprobado por el laboratorio, con ruedas despejadas,
velocidad baja y paro físico listo. El comando de teleop depende del driver y
no aparece en este repositorio; no sustituyas ese procedimiento con una orden
`cmd_vel` improvisada.

**Esperado:** desplazamiento en la dirección ordenada, odometría coherente y
paro inmediato. Si el robot no se mueve, mide tópico recibido, watchdog,
batería y odometría antes de subir velocidades.

## 5. Odometría y TF real

```bash
ros2 topic info /robot3/odom --verbose
ros2 topic hz /robot3/odom
ros2 topic echo /robot3/odom --once
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 action list -t | grep navigate_to_pose
```

**Esperado:** odometría finita y TF continua; Nav2 requiere `map → odom`
válida y acción `NavigateToPose`. Si no existe `map → odom`, inicia el
localizador aprobado y no ejecutes modo odometría todavía.

## 6. Visión real y retorno al centro

Tras validar detecciones, controlador desarmado, un único publicador y parada:

```bash
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=real modo:=vision arm:=true
```

Supervisa el error y velocidad en la salida del nodo. **Esperado:** orden
20→21→22→23→centro, paradas estables en cada destino y cero final. Si pierde
el 59 o cualquiera de los objetivos, debe mandar cero; pulsa paro físico si
el robot continúa en movimiento. Interrumpe con Ctrl+C si aparecen comandos
duplicados, errores de buffer o rumbo contrario.

Para Nav2, detén la sesión anterior y usa:

```bash
ros2 launch eurobot_gazebo sprint4.launch.py entorno:=real modo:=odometria arm:=true
```

Confirma objetivo alcanzado y el regreso al centro; cancela la acción y para
si la localización se degrada.

## 7. Paro y demostración final

Al cerrar, Ctrl+C y confirma que cesó el publicador. Como orden cero adicional
si el tópico está conectado:

```bash
ros2 topic pub --once /robot3/cmd_vel geometry_msgs/msg/Twist "{}"
```

La orden cero no reemplaza el paro físico. Guarda logs con los cuatro errores
finales, salida de `/robot3/odom`, tópicos activos y resultado del regreso al
centro. Solo declara recorrido completo si el robot llega a 20, 21, 22, 23 y
al centro en esa sesión.
