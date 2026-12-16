# Proyecto de Robótica · PhantomX Pincher X100

Sistema de control del manipulador PhantomX Pincher P1 con ROS 2 Lyrical. Integra un Teach Pendant, gemelo digital en RViz, control articular y cartesiano, reconocimiento de accesorios de PVC (codo, tee y unión) mediante cámara y control de los motores DYNAMIXEL AX-12A.

## 1. Estructura del repositorio

```text
Proyecto-Robotica/
├── phantom_ws/
│   ├── src/
│   │   ├── pincher_control/
│   │   ├── pincher_description/
│   │   └── phantomx_pincher_description/
│   └── diagnostico/
├── teach_pendant/
│   ├── teach_pendant.py
│   └── limites_phantom.json
├── pincher_vision/
│   ├── vision.py
│   ├── montaje_655.yaml
│   ├── plantillas.json
│   ├── cinematica_inversa_vision.py
│   └── aproximar_union.py
├── documentacion/
├── .gitignore
└── README.md
```

El único workspace operativo es `phantom_ws`. La versión definitiva de la interfaz, anteriormente denominada `control_integral_auto_real_fluido.py`, se encuentra en `teach_pendant/teach_pendant.py`. El Teach Pendant inicia automáticamente el gemelo digital en RViz y el publicador del modelo del robot.

## 2. Preparación e instalación

### Requisitos

- Ubuntu 26.04 LTS y ROS 2 Lyrical instalado.
- Computador con sesión gráfica, terminal Bash y acceso al robot.
- Cámara Logitech USB UVC (montaje cenital a 655 mm, resolución de 640 × 480).
- PhantomX Pincher con motores AX-12A y adaptador DYNAMIXEL conectado por USB.
- Dependencias de ROS 2: RViz 2, xacro, robot_state_publisher, DYNAMIXEL SDK, cv_bridge y v4l2_camera.
- Python del sistema con NumPy, SciPy, OpenCV, PyYAML, Tkinter y Pillow/ImageTk.

Con ROS 2 instalado y su repositorio APT configurado, las dependencias de visión e interfaz se pueden preparar con:

```bash
sudo apt update
sudo apt install v4l-utils ros-lyrical-v4l2-camera ros-lyrical-cv-bridge \
  python3-opencv python3-numpy python3-scipy python3-yaml \
  python3-tk python3-pil python3-pil.imagetk
```

### Descargar el proyecto

Mientras la reorganización está en su rama de trabajo, clona esa versión:

```bash
cd ~
git clone -b reorganizacion-proyecto https://github.com/Snegunal/Proyecto-Robotica.git
cd ~/Proyecto-Robotica
```

Una vez integrada la reorganización en `main`, basta con clonar el repositorio sin la opción `-b reorganizacion-proyecto`. Si ya tienes el repositorio en otra carpeta (por ejemplo, `~/Proyecto-Robotica-Limpio`), conserva esa ruta y úsala en los comandos siguientes; no es necesario volver a clonarlo.

### Compilar el workspace (primera instalación o cambios en los paquetes ROS)

```bash
cd ~/Proyecto-Robotica/phantom_ws
source /opt/ros/lyrical/setup.bash

# Si rosdep ya está configurado en el equipo:
rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep pincher
```

La compilación debe reconocer tres paquetes: `pincher_control`, `pincher_description` y `phantomx_pincher_description`. Los directorios `build/`, `install/` y `log/` se generan localmente; no es necesario descargarlos ni subirlos a Git.

## 3. Puesta en marcha del sistema completo

Conecta la cámara Logitech, el adaptador DYNAMIXEL y la alimentación del manipulador. Comprueba que la zona de movimiento esté despejada, que la estación corresponda a la configuración calibrada y que el paro del robot esté disponible.

Abre **cuatro terminales independientes** y mantenlas abiertas durante la ejecución. Todas utilizan `ROS_DOMAIN_ID=42` y `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, por lo que este procedimiento supone que los nodos se ejecutan en el mismo computador.

### Terminal 1 — Teach Pendant y RViz

```bash
cd ~/Proyecto-Robotica
source /opt/ros/lyrical/setup.bash
source phantom_ws/install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

python3 teach_pendant/teach_pendant.py
```

Se abrirán la interfaz del Teach Pendant y RViz con el modelo del PhantomX Pincher y la ventosa. No inicies otros publicadores de `/joint_states` o `/robot_description`, ni otro Teach Pendant en paralelo.

### Terminal 2 — Cámara Logitech

```bash
source /opt/ros/lyrical/setup.bash

export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

v4l2-ctl --list-devices
```

Identifica la Logitech (en el equipo de prueba aparece como `UVC Camera (046d:0825)`). En el último arranque correspondía a `/dev/video4`. La numeración puede variar; selecciona el dispositivo de captura de video y no la cámara infrarroja del portátil.

```bash
ros2 run v4l2_camera v4l2_camera_node --ros-args \
  -p video_device:=/dev/video4 \
  -p 'image_size:=[640,480]' \
  -p pixel_format:=YUYV
```

La cámara publica los cuadros en `/image_raw`. Si aparece el aviso de que no se encuentra el archivo YAML de calibración intrínseca de ROS, comprueba que las imágenes sigan llegando; el detector utiliza adicionalmente la calibración geométrica del montaje cenital.

### Terminal 3 — Detección de piezas

```bash
cd ~/Proyecto-Robotica/pincher_vision
source /opt/ros/lyrical/setup.bash

export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

python3 vision.py --tablero montaje_655.yaml
```

Se abrirá la ventana de visión. Coloca las piezas acostadas y separadas dentro de la zona de recogida. El detector identifica el tipo de tubería y publica sus coordenadas en milímetros en `/pincher/vision/piezas`. El Teach Pendant recibe la imagen y las detecciones.

El archivo `montaje_655.yaml` corresponde al montaje cenital utilizado durante el desarrollo. Si se cambia la posición de la cámara, su altura, orientación o la mesa, se debe volver a comprobar la calibración antes de ordenar movimientos físicos.

### Terminal 4 — Controlador del robot físico

```bash
cd ~/Proyecto-Robotica/phantom_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

ls -l /dev/ttyUSB*
```

Comprueba el puerto del adaptador. En el equipo de prueba es `/dev/ttyUSB0`; cuando corresponda, cambia ese valor en el comando.

```bash
ros2 run pincher_control control_servo --ros-args \
  -p motor_model:=ax12a \
  -p use_hardware:=true \
  -p port:=/dev/ttyUSB0 \
  -p home_on_startup:=false \
  -r /joint_states:=/pincher/joint_states_raw
```

Este comando inicia la comunicación con los motores reales y remapea la realimentación articular a `/pincher/joint_states_raw`. No ordena un retorno a HOME al arrancar y el controlador consolidado inicia con el torque deshabilitado. No ejecutar `pincher_system.launch.py` ni otro controlador al mismo tiempo.

## 4. Comprobación y operación

| Componente | Resultado esperado |
|---|---|
| Teach Pendant | Interfaz de control abierta y conectada a las posiciones articulares. |
| RViz | Gemelo digital con el modelo del robot y la ventosa. |
| Cámara | Imágenes de la Logitech a 640 × 480. |
| Visión | Detecciones de codos, tees y uniones, con coordenadas de recogida. |
| Controlador | Comunicación DYNAMIXEL inicializada y realimentación articular válida. |

Antes de habilitar el torque, verifica la correspondencia de las posiciones y sentidos articulares, los ceros, el TCP y los límites en `teach_pendant/limites_phantom.json` con el montaje físico. Habilita el torque desde el Teach Pendant únicamente cuando estas condiciones estén verificadas. No ejecutes una secuencia automática si la detección, la calibración o el estado articular no son correctos.

Para diagnosticar la comunicación, abre una terminal adicional:

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

ros2 topic list
ros2 topic echo /pincher/vision/piezas --once
ros2 topic echo /pincher/joint_states_raw --once
```

| Tópico | Función |
|---|---|
| `/image_raw` | Imágenes de cámara. |
| `/pincher/vision/piezas` | Detecciones y coordenadas. |
| `/pincher/joint_states_raw` | Realimentación de los motores físicos. |
| `/joint_states` | Estados del gemelo digital. |
| `/pincher/command` | Consignas articulares al controlador. |

La interfaz puede guardar poses en `teach_pendant/poses_phantom.json` y ajustes en `teach_pendant/offset_vision.json`, según las acciones del operador. Estos valores dependen del montaje; no reutilices calibraciones de otra estación sin comprobarlas.

### Cierre

Detén las secuencias desde el Teach Pendant, deja el manipulador en una condición segura (considera que al deshabilitar el torque el brazo puede perder sustentación) y cierra los procesos. Puedes detener los nodos individualmente con `Ctrl+C`.

## 5. Documentación técnica

- [Enunciado del proyecto final](documentacion/Proyecto_Final_Robotica_2026-II.pdf).
- [Guía de visión y calibración](pincher_vision/README.md).
- [Registro de la reorganización del código](documentacion/CAMBIOS.md).

El script `pincher_vision/aproximar_union.py` se conserva como ensayo independiente y no es necesario para ejecutar las cuatro terminales del Teach Pendant. Utiliza una configuración y dominio ROS distintos (23), por lo que no debe ejecutarse simultáneamente con el sistema descrito aquí.
