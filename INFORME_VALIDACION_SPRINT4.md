# Informe de validación — Sprint 4

## Resumen

Workspace en rama `sprint3`, commit base `e0678d7`. El paquete Eurobot y
varios archivos locales ya existían sin seguimiento por Git; los cambios
locales se conservaron. Se creó una copia de recuperación previa a cambios:
`/tmp/g03_prii3_ws_pre_sprint4_20261217.tar.gz` (SHA-256
`0d67d6282e69d03690a6451fdba12f4a72a958c7e009f78d2483c348240409f3`).

La alternativa de odometría usa Nav2 y mantiene su implementación intacta;
sigue validada tres veces. El fallo visual era de encuadre de Gazebo: la cámara
cenital mostraba el eje de 3 m del tablero sobre la dimensión vertical, cuyo
campo cubría solo unos 2,3 m. Al llegar a 23, el robot quedaba en el borde y
el marcador 59 salía del encuadre al girar. Roté únicamente el yaw de la cámara
cenital 90°; el launch visual completó centro → 20 → 21 → 22 → 23 → centro en
tres ejecuciones, con cero final confirmado por rosbag2.

## Matriz de requisitos

| PBI | Requisito | Archivo responsable | Prueba ejecutada | Resultado | Evidencia | Estado |
| --- | --- | --- | --- | --- | --- | --- |
| 4.1 | Detección IDs 20–23 y 59, centros, JSON y desaparición | `detect_aruco_cenital.py` | 22 tests sintéticos y detección con cámara cenital simulada | Gazebo registró 20–23 y 59 tras añadir zona blanca; hardware real pendiente | `test/test_sprint4.py`; tras girar cámara: 20 (358,234), 21 (921,234), 22 (358,485), 23 (921,485), 59 variable dentro del encuadre | VERIFICADO EN SIMULACIÓN |
| 4.2 | Ruta por Nav2/odometría con orden y retorno | `navegacion_odometria.py`, `navigation.launch.py` | Recorrido completo desde `sprint4.launch.py`, tres veces | Centro → 20 → 21 → 22 → 23 → centro; Nav2 informa `Goal succeeded` en cada objetivo y `MISION COMPLETADA` | Salida del launch, poses Nav2 al inicio de cada tramo | RECORRIDO COMPLETO EN SIMULACIÓN; HARDWARE PENDIENTE |
| 4.3 | Control visual, límites, llegada y pérdida de detección | `navegacion_visual_real_suave.py`, cámara de `worlds/eurobot.world` | Tres recorridos completos desde `sprint4.launch.py`, con rosbag2 de detecciones, odometría y velocidad | Regresos confirmados; errores finales visuales 9.6, 7.9 y 9.2 cm. En los tres bags el último `Twist` fue cero | `/tmp/sprint4_visual_run1`, `run2`, `run3`; logs Gazebo | RECORRIDO COMPLETO Y REPRODUCIBLE EN SIMULACIÓN |
| 4.4 | Un launch y comandos definitivos | `launch/sprint4.launch.py`, README | `--show-args`, ejecutables instalados, dos modos sim y dos modos real desarmados | Sim odometría y visión completas; real visión inicia desarmada; real odometría necesita odometría/TF para activar Nav2 | Salidas de launch y rosbag2 | MATRIZ DE MODOS DISPONIBLE; VALIDACIÓN FÍSICA PENDIENTE |
| 4.1–4.4 | Integración física completa | Driver/cámara/localización Robot 3 | No disponible en este entorno | Requiere hardware, red ROS y supervisión | Checklist físico | PENDIENTE DE HARDWARE |

## Comprobaciones ejecutadas

- Python 3.10.12; ROS 2 Humble; Gazebo Classic; OpenCV 4.5.4 con `cv2.aruco`;
  colcon, pytest, Nav2 y `cv_bridge` disponibles.
- `colcon build --packages-select eurobot_gazebo --symlink-install`: correcto
  tras el ajuste visual; `ros2 pkg executables` confirma los nodos usados por
  el launch (`navegacion_odometria`, `navegacion_visual_real_suave` y detector).
- `colcon build`: 7 paquetes compilados correctamente.
- `colcon test --packages-select eurobot_gazebo --python-testing pytest
  --pytest-args -q`: 22 pasaron.
- `rosdep check --from-paths src/eurobot_gazebo --ignore-src`:
  todas las dependencias del paquete están satisfechas.
- Suite completa colcon: 37 tests, 4 fallos de estilo heredados de
  `g03_prii3_move_jetbot`, `g03_prii3_move_turtlebot`,
  `g03_prii3_nav_turtlebot` y `g03_prii3_turtlesim`; 5 omitidos.
- AST Python, XML/SDF (18 SDF y `package.xml`) y YAML inspeccionados: válidos.
- `ros2 pkg executables eurobot_gazebo`: detector y cuatro nodos de navegación
  aparecen instalados.
- `ros2 launch eurobot_gazebo sprint4.launch.py --show-args`: correcto; muestra
  `entorno`, `modo`, `namespace`, `robot_id`, cámara, `front_edge`, GUI y `arm`.
- `ros2 launch ... entorno:=bad`: rechazado con el mensaje esperado.
- Con `GAZEBO_MASTER_URI` aislado y `arm:=false`, Gazebo inició sin colisión,
  el robot se spawneó correctamente y la cámara detectó 20, 21, 22, 23 y 59.
  Un frame capturado confirmó la vista del tablero; el detector fuera de
  línea también decodificó los cuatro objetivos. Esta es validación de
  detección en simulación, no del recorrido autónomo completo.
- Antes de corregir las placas, el patrón 20–23 no tenía zona blanca de
  silencio. Se confirmó que `detectMarkers` no decodifica el patrón sin ese
  margen; al añadir una placa blanca de 2,5 cm equivalente a la del robot,
  quedó resuelta la detección simulada de los cinco IDs.
- Odometría: tres recorridos completos, ejecutados desde el launch único con
  Nav2 y GUI desactivada. Objetivos alcanzados en orden; el nodo imprimió
  `MISION COMPLETADA: 4 ArUcos visitados y regreso al centro`. Una tercera
  ejecución capturó `/robot3/cmd_vel` con rosbag2 hasta el final: el último
  mensaje es `linear.x=0.0`, `angular.z=0.0`.
- Diagnóstico visual: imagen de cámara de 1280×720; cámara fija en
  `(1.5, 1.0, 3.0) m`, pitch `1.570796 rad`, FOV horizontal `1.2 rad`.
  A esa distancia, la cobertura era aprox. 4.1 m horizontal × 2.3 m vertical.
  Sin yaw, el eje largo del tablero ocupaba la dimensión vertical; el mapa
  visible mostraba 20/21 separados 563 px en vertical y 21/23 separados 250 px
  en horizontal. El robot llegó a `(734, 38) px`, pegado al borde superior;
  al girar para el centro, 59 salió del encuadre. No estaba oculto por el
  chasis: las imágenes mostraron que la cámara recortaba ese extremo del
  tablero.
- Corrección exclusivamente de Gazebo: yaw de la cámara cenital `0 →
  1.570796 rad`, sin cambiar resolución, altura, FOV, calibración ni offsets.
  La dimensión de 3 m ahora queda a lo ancho. Las detecciones quedaron en
  torno a 20 `(358,234)`, 21 `(921,234)`, 22 `(358,485)`, 23 `(921,485)` px;
  el marcador 59 permaneció visible durante el retorno.
- Cálculo del regreso: centro inicial guardado al iniciar en coordenadas
  `(u,v)` y equivalente de odometría `(1.5, 1.0) m`. Al cambiar desde 23, el
  bag registró pose `(2.232, 0.806) m`, yaw `−0.003 rad`; el vector al centro
  tiene rumbo `165.2°`, concordante con el error de imagen registrado `163.7°`.
  El mando angular positivo giró hacia el centro, no hacia el exterior. En el
  regreso no se usó marcha atrás. No se cambió el controlador ni sus offsets.
- Visión, tres repeticiones: centro alcanzado con errores de `9.6 cm`,
  `7.9 cm` y `9.2 cm`. Los bags `/tmp/sprint4_visual_run1`, `run2` y `run3`
  registraron detecciones 20–23/59, `/robot3/odom` y `/robot3/cmd_vel`; los
  últimos pares fueron `(0.0, 0.0)`.
- Modos reales desarmados: visión inició detector y controlador con `arm:=false`.
  Odometría inició Nav2 y el nodo de misión desarmado; los servidores Nav2 no
  pudieron activarse al no existir TF `odom → base_link`, ausente por no haber
  conectado el robot. No se envió movimiento físico.
- `colcon test --packages-select eurobot_gazebo --python-testing pytest
  --pytest-args -q`: los 22 tests del paquete pasan; el `test-result` acotado
  a `build/eurobot_gazebo` da 22 tests, cero fallos. La agregación global del
  workspace incluye cuatro fallos de estilo de otros paquetes y no afecta a
  Eurobot.
- Tres bags visuales confirman cero final y el retorno al centro. La posición
  final derivada de odometría quedó a `8.79 cm`, `6.85 cm` y `8.46 cm` del
  punto de inicio, coherente con la medida visual.
- La introspección ROS en el sandbox ordinario está limitada por sockets; los
  tópicos del Gazebo aislado sí se comprobaron durante la ejecución autorizada.
  No se inspeccionó un grafo de robot físico.
- Prueba física: no realizada; hardware no accesible desde esta sesión.

## Cambios realizados

- Unificado el formato de mensaje individual del detector con el contrato JSON
  consumido por el controlador; se conserva el JSON agregado.
- Añadidos `u/v`, rumbo del ArUco robot y validación de valores finitos.
- El controlador visual usa transformación entre imagen y tablero, timeout de
  detección del robot y armado explícito. Se eliminó el mínimo de 0,030 m/s
  específico del objetivo 21; queda 0,018 m/s para aproximación final.
- Corregido el orden del recorrido de odometría y parametrizadas sus poses.
- Añadidos ejecutables `console_scripts`, dependencias y launch único.
- Añadidos modelos y ubicaciones Gazebo para marcadores 20–23, margen blanco
  de 2,5 cm para lectura fiable y namespace ROS configurable en el plugin.
- Añadidos 22 tests, sección Sprint 4 al README, presentación y checklist.
- `.gitignore` ampliado para artefactos pytest, egg-info y coverage.

## Limitaciones y riesgos pendientes

- La geometría visual asume separaciones entre objetivos de 1.8 × 0.8 m y usa
  la calibración `OFFSET_PX` existente. Confirmar escala y perspectiva en la
  cámara que se usará.
- El rumbo depende de `front_edge`; verificar su valor con el montaje real.
- La navegación por odometría depende de Nav2, mapa, odometría y TF. En real
  debe existir `map → odom`; el paquete no proporciona el localizador.
- El paquete no integra el driver real ni el driver de cámara USB cenital.
- La cámara de Gazebo ya cubre el tablero tras su rotación. La cámara física
  debe comprobarse por separado; este ajuste de yaw solo corresponde al mundo
  simulado y no modifica la calibración real.
- Las detecciones visuales periódicas pueden activar el watchdog cuando faltan;
  el robot se detiene y retoma solo con una nueva detección. No se desactivó.
- La detección real, retorno visual físico, odometría integrada y demostración
  física siguen pendientes.
- Los fallos de flake8 en cuatro paquetes ajenos se mantienen; no se alteraron
  para reducir el alcance.

## Git, recuperación e integración

La copia de seguridad previa a la integración está en
`/tmp/g03_prii3_ws_pre_integration_20261217.tar.gz` (SHA-256
`4f37ad648702c88e4bc36276682a9cf6ca153d424b2a279492577b58aefbf149`). La
integración se prepara desde `origin/main` en una rama aislada para conservar
los cambios locales de Sprint 3. Solo se incluyen fuentes, modelos, mapas,
configuración, launch, pruebas y documentación necesarios para Sprint 4; se
excluyen cachés, compilaciones, rosbag y archivos ZIP duplicados no usados por
el mundo.

La rama final y el hash de integración se consultan con `git log` en el
repositorio remoto. La validación física sigue pendiente y no forma parte de
la evidencia de simulación.
