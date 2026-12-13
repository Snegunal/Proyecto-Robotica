# Proyecto de Robótica · Etapa 1 del Pincher P1

El PhantomX Pincher P1 usa una Logitech USB cenital para reconocer codos de 90°, tees y uniones rectas de PVC de ½ pulgada. OpenCV estima un punto de aproximación sobre la pieza. La cinemática inversa calcula cómo llevar la ventosa a ese punto y el controlador AX-12A mueve el brazo. El proyecto abarca la **visión y las pruebas de aproximación del Pincher de la etapa 1**.

- [Guía técnica de visión y calibración](pincher_vision/README.md)
- [Contexto de continuidad para personas y asistentes de IA](CONTEXTO_IA.md)

## Estado al 13 de diciembre de 2026

| Componente | Estado |
| --- | --- |
| Cámara, detección y coordenadas | Logitech probada con ROS 2 Lyrical. Se reconocen las tres clases. El montaje actual convierte los píxeles a milímetros en `baseFija_link`. La unión de pie se marca para reorientación. |
| Punto de aproximación de la tee | La cruz se coloca en la derivación perpendicular, entre la bifurcación y su boca. Se revisó en 12 detecciones de fotos con orientaciones distintas. |
| Ventosa y cinemática | La simulación muestra el acople y la ventosa. La posición de `suction_tcp` calculada coincide con el URDF en 150 posturas de prueba. |
| Control real | Se detectaron los cinco AX-12A. Se leyeron las posiciones y se comprobó el sentido de giro del brazo frente a RViz. Se hizo una prueba física en el aire. |
| Secuencia por Enter | Implementada la aproximación, el descenso de 15 mm y la subida de 150 mm con inclinación variable. Las tres clases pueden seleccionarse. Las comprobaciones numéricas cubren posiciones de ejemplo. |
| Validación pendiente | Repetibilidad de la secuencia completa con cada pieza, error del TCP medido físicamente y sellado de la ventosa. La bomba y la confirmación de agarre quedan por integrar. |

## Archivos principales

| Archivo | Para qué sirve |
| --- | --- |
| [vision.py](pincher_vision/vision.py) | Suscribe `/image_raw`, clasifica siluetas, muestra el punto candidato y publica las detecciones. |
| [montaje_655.yaml](pincher_vision/montaje_655.yaml) | Calibración del montaje actual, zona circular y umbral inicial de 200. |
| [plantillas.json](pincher_vision/plantillas.json) | Siluetas de referencia. El nodo puede guardar plantillas personales en `~/.ros/pincher_vision/`. |
| [config.yaml](pincher_vision/config.yaml) | Configuración de la calibración anterior con hoja carta a 620 mm. |
| [aproximar_union.py](pincher_vision/aproximar_union.py) | Ensayo en RViz y secuencia real para unión, tee o codo. Conserva el nombre original. |
| [cinematica_inversa.py](Inversa/phantom_ws/actividades/cinematica_inversa.py) | Cinemática analítica alineada con el URDF. Admite la pinza original y la ventosa. |
| [robot.xacro](phantom_ws/src/pincher_description/urdf/robot.xacro) | Modelo de referencia del brazo y la estación, con `baseFija_link`, `tool` y `suction_tcp`. |
| [pincher_system.launch.py](phantom_ws/src/pincher_control/launch/pincher_system.launch.py) | Arranca el controlador, el publicador de estados y, opcionalmente, RViz y la GUI. |
| [phantom_ws/scripts](phantom_ws/scripts) | Avance de cinemática directa, mediciones de calibración y rutinas de movimiento. |

## Preparación

Se usa Ubuntu 26.04, ROS 2 Lyrical, Python del sistema, OpenCV, NumPy, PyYAML, `cv_bridge`, RViz, xacro y DYNAMIXEL SDK. Consulta la [instalación de visión](pincher_vision/README.md#instalación) para los paquetes. La cámara se probó a **640 × 480 en YUYV**. El adaptador del Pincher se probó con AX-12A, protocolo 1.0, 1 Mbps y los IDs 1 a 5.

Compila el **phantom_ws dentro del repositorio** al preparar otro equipo o después de modificar los launch, el URDF, sus mallas o paquetes ROS. Ejecuta desde esa carpeta:

```bash
source /opt/ros/lyrical/setup.bash
colcon build --base-paths src/pincher_description src/pincher_control \
  --packages-select pincher_description pincher_control
source install/setup.bash
```

Los scripts de visión y cinemática se ejecutan desde sus fuentes. Los cambios en esos Python o en el YAML se aplican al reiniciar el proceso. Los directorios `build/`, `install/`, `log/` y `__pycache__/` contienen archivos generados. Construye los paquetes en la máquina de destino.

## Procedimiento en cuatro terminales

Usa **`ROS_DOMAIN_ID=23` en todas**. El valor debe establecerse antes de arrancar cada proceso.

### 1. Cámara

Identifica la Logitech con `v4l2-ctl --list-devices`. En el equipo de prueba suele aparecer en `/dev/video2`; la numeración puede cambiar.

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=23
ros2 run v4l2_camera v4l2_camera_node --ros-args \
  -p video_device:=/dev/video2 -p 'image_size:=[640,480]' -p pixel_format:=YUYV
```

### 2. Visión

```bash
cd ~/ros2_lyrical/Proyecto/Proyecto-Robotica/pincher_vision
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=23
python3 vision.py --tablero montaje_655.yaml
```

Pon una pieza acostada dentro del círculo verde. La ventana debe mostrar su clase y coordenadas en **mm**. Pulsa **s** para guardar una imagen sin anotaciones y **q** para salir. La barra de umbral cambia la sesión actual. Para conservar un ajuste al reiniciar, edita `umbral` en el YAML.

### 3. Controlador

Para el ensayo con el brazo desconectado puedes saltar esta terminal y usar `--desde-cero` en la siguiente. Para simular el controlador, usa el mismo lanzamiento con `use_hardware:=false`.

Para probar el brazo real, deja libre la zona de movimiento, comprueba el puerto con `ls -l /dev/serial/by-id/` y cierra otras aplicaciones que usen el adaptador o publiquen en `/pincher/command`. **El arranque con hardware habilita torque**. `home_on_startup:=false` evita enviar una consigna de retorno a inicio.

```bash
cd ~/ros2_lyrical/Proyecto/Proyecto-Robotica/phantom_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=23
ros2 launch pincher_control pincher_system.launch.py \
  use_hardware:=true motor_model:=ax12a port:=/dev/ttyUSB0 \
  home_on_startup:=false use_suction_cup:=true use_meshes:=true \
  start_gui:=false start_rviz:=false
```

Espera **Comunicación DYNAMIXEL inicializada correctamente**. Si quieres confirmar los cinco IDs sin mover el brazo, con el controlador cerrado ejecuta:

```bash
ros2 run pincher_control scan_dynamixel --ros-args \
  -p port:=/dev/ttyUSB0 -p baudrate:=1000000 \
  -p protocol_version:=1.0 -p min_id:=1 -p max_id:=5
```

### 4. Ensayo en RViz y ejecución por Enter

```bash
cd ~/ros2_lyrical/Proyecto/Proyecto-Robotica/pincher_vision
source /opt/ros/lyrical/setup.bash
source ../phantom_ws/install/setup.bash
export ROS_DOMAIN_ID=23
ros2 topic list --no-daemon
python3 aproximar_union.py --ensayo-real --pieza codo
```

Elige `--pieza codo`, `--pieza tee` o `--pieza union`. La clase por defecto es `union`. Antes del ensayo deben aparecer `/image_raw` y `/pincher/vision/piezas`. Si partes de la postura física, debe aparecer también `/joint_states`.

- **Ensayo:** RViz abre primero. Cuando veas el Pincher, pulsa **Enter en la terminal del script**. Se toma una detección nueva y se anima una vez la aproximación desde la postura leída. Si falta una pieza, la ventana queda abierta y permite volver a pulsar Enter. Un resultado rechazado puede verse en RViz y sigue rechazado para el brazo. Si no tienes controlador activo, usa `--ensayo-real --desde-cero`. El ensayo publica a la vista previa, sin enviar comandos al controlador.
- **Prueba real:** después de revisar el ensayo, ciérralo con Ctrl+C y deja el brazo y la pieza en la misma posición. Ejecuta el comando de abajo. Al pulsar la tecla se vuelve a leer la detección, por lo que debes repetir el ensayo si cambiaste el montaje, la posición de la pieza o la postura inicial.

```bash
python3 aproximar_union.py --robot-real --pieza codo
```

**En este modo, cada Enter puede mover el brazo.** Espera el mensaje de confirmación de cada etapa antes de pulsar el siguiente.

| Enter | Acción |
| --- | --- |
| 1 | Aproxima `suction_tcp` al X,Y detectado con **Z = 66 mm** y **phi = 180°**. Esto deja 60 mm sobre la cara verde, que está a Z = 6 mm. |
| 2 | Baja **15 mm** hasta **Z = 51 mm**, manteniendo X,Y y la ventosa vertical. |
| 3 | Sube **150 mm** hasta **Z = 201 mm**. Conserva X,Y y permite variar la inclinación para encontrar una solución continua. |

Solo se envía una etapa si pasa sus comprobaciones. Antes de mover, el controlador debe confirmar velocidad DYNAMIXEL **20 en 5/5 motores**. Los pasos articulares se limitan a **5°** y se comprueba la llegada antes de mandar el siguiente. El seguimiento usa tres lecturas dentro de **2°**, salvo los puntos intermedios de la subida, que admiten dos lecturas dentro de **3°**. La trayectoria de subida se valida completa antes de enviar su primer tramo. El primer ensayo en RViz anima la aproximación. El descenso y la subida se calculan después con las lecturas y la postura correspondientes.

Si quieres comprobar la pose reportada, hazlo en otra terminal con el mismo dominio:

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=23
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo baseFija_link suction_tcp
```

TF muestra la traslación en **metros**. Describe lo calculado a partir de las articulaciones leídas y del URDF. Para conocer el error físico de la ventosa, compara con una medida independiente del brazo.

## Calibración y comprobaciones rápidas

- **Montaje actual.** La cámara está a 655 mm desde la cara verde y el tablero mide 99 × 99 mm. En la imagen, +X apunta hacia arriba, +Y a la izquierda y Y = 0 pasa por el centro del tablero. El borde junto al «5» está a X = +25 mm de forma provisional. Ajusta `tablero.x_borde_mm` si lo vuelves a medir. Conserva la resolución de 640 × 480 y vuelve a medir las esquinas si mueves la cámara. Consulta la [guía de calibración](pincher_vision/README.md#montaje-final-con-tablero-de-99-mm).
- **Sin imagen.** Confirma que exista `/image_raw` en el dominio 23 y que el controlador de video abra la Logitech correcta.
- **Sin piezas o clase incierta.** Acomoda la pieza dentro del círculo, comprueba el contorno y ajusta el umbral. La luz y los objetos claros dentro de la zona pueden afectar la clasificación.
- **Falta `/joint_states`.** Revisa si el controlador sigue vivo y si usa el puerto y el dominio correctos. Para una animación sin el brazo usa `--ensayo-real --desde-cero`.
- **RViz quieto.** Mira la ventana que abre el ensayo y el panel **Pincher animado**. Usa `world` como marco fijo. El panel lee un URDF temporal y las transformaciones usan el espacio `pincher_preview/`.
- **Sin solución o tramo rechazado.** Lee la causa en la terminal. Distingue un objetivo fuera de alcance, un límite articular, un descenso no comprobado y un fallo de seguimiento. La velocidad no cambia el alcance. No conviertas una pose del diagnóstico en un comando físico sin revisar los límites y despejar el trayecto.
