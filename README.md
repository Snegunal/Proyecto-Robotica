# ROS 2 Lyrical · PhantomX Pincher X100

Workspace consolidado a partir de la copia del 15 de diciembre de 2026, para Ubuntu 26.04 / ROS 2 Lyrical. El archivo ZIP original queda como respaldo.

## Estructura

```text
ros2_lyrical/
├── phantom_ws/                  # Único workspace operativo del manipulador
│   ├── src/
│   │   ├── pincher_control/     # Controlador DYNAMIXEL y adaptador de estados
│   │   ├── pincher_description/ # Modelo de estación usado por visión
│   │   └── phantomx_pincher_description/ # Gemelo URDF del Teach Pendant
│   └── diagnostico/            # Lectura y comprobación de motores
├── teach_pendant/
│   ├── teach_pendant.py         # Última versión: auto real fluido
│   └── limites_phantom.json     # Configuración original, revisar antes de uso real
├── pincher_vision/              # Cámara, visión, calibración y prueba separada
├── KIT_Phantom_X_Pincher_ROS2/  # Kit original de referencia, no compilar aquí
├── actividades/                 # Todo el material de laboratorio disponible
│   ├── Actividad_04/
│   ├── Actividad_07/
│   ├── Actividad_12/
│   ├── Actividad_13/
│   ├── Calibracion/
│   ├── Coreografia/
│   ├── Movimiento_sinusoidal/
│   ├── Secuencias/
│   └── ROS2_basico/
├── documentacion/               # Enunciado del proyecto, diagramas TF
└── .gitignore
```

El Teach Pendant no es un paquete ROS ni un workspace adicional: es una aplicación Python que utiliza los paquetes instalados en `phantom_ws`. El KIT conserva el árbol original, incluido su `phantom_ws` de referencia, pero tiene `COLCON_IGNORE` y no forma parte de la compilación operativa. Las prácticas básicas se guardan dentro de actividades, con sus propios `src/` si deben compilarse.

## 1. Instalación inicial

Extrae el ZIP en una ubicación nueva. No sobrescribas tu instalación que funcionaba. Puedes renombrar tu carpeta anterior como respaldo antes de mover esta a `~/ros2_lyrical`.

En una terminal (sustituye la ruta si elegiste otra):

```bash
cd ~/ros2_lyrical/phantom_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep -E 'pincher_control|pincher_description|phantomx_pincher_description'
```

Se eliminaron los directorios generados `build/`, `install/`, `log/` y cachés; se regeneran durante la compilación. Deben estar instaladas las dependencias que utilizaba el proyecto en el equipo original (ROS 2, xacro, RViz, robot_state_publisher, DYNAMIXEL SDK, OpenCV, cv_bridge, NumPy, SciPy, Tkinter, Pillow, PyYAML y v4l2_camera, entre otras). No se incluye ROS 2 ni se cambia su instalación.

## 2. Abrir solo el Teach Pendant en simulación

```bash
cd ~/ros2_lyrical
source /opt/ros/lyrical/setup.bash
source phantom_ws/install/setup.bash
python3 teach_pendant/teach_pendant.py
```

El propio Teach Pendant fija el dominio 42 y descubrimiento LOCALHOST, genera su URDF con ventosa y abre RViz y robot_state_publisher. No inicies sliders, otro RViz con publicador de estados, ni otro Teach Pendant en paralelo.

El script guardará las poses y los ajustes de visión en su propia carpeta (`poses_phantom.json` y `offset_vision.json`), cuando correspondan. Estos archivos no estaban presentes en la copia y no se inventaron.

## 3. Sistema integrado con visión

Los siguientes comandos son una guía para comprobar el flujo en simulación y en el mismo equipo. Todas las terminales usan el dominio 42. Se puede cambiar la ruta del dispositivo de cámara después de consultar `v4l2-ctl --list-devices`.

**Terminal 1 — cámara**

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
v4l2-ctl --list-devices
# Cambia /dev/video2 por el dispositivo correcto.
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:=/dev/video2 -p 'image_size:=[640,480]' -p pixel_format:=YUYV
```

**Terminal 2 — visión**

```bash
cd ~/ros2_lyrical/pincher_vision
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 vision.py --tablero montaje_655.yaml
```

**Terminal 3 — controlador simulado**

```bash
cd ~/ros2_lyrical
source /opt/ros/lyrical/setup.bash
source phantom_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run pincher_control control_servo --ros-args -p motor_model:=ax12a -p use_hardware:=false -p home_on_startup:=false -r /joint_states:=/pincher/joint_states_raw
```

Se ejecuta el nodo directamente para que su realimentación use `/pincher/joint_states_raw`; el Teach Pendant publica los estados del gemelo en `/joint_states` y administra su propia vista. No se utiliza `pincher_system.launch.py` a la vez que el Teach Pendant.

**Terminal 4 — Teach Pendant**

```bash
cd ~/ros2_lyrical
source /opt/ros/lyrical/setup.bash
source phantom_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 teach_pendant/teach_pendant.py
```

Comprueba la conectividad de ROS 2 con `ros2 topic list`, `ros2 topic echo /pincher/vision/piezas --once` y `ros2 topic echo /pincher/joint_states_raw --once` en ese mismo dominio.

**Robot físico:** antes de modificar la consigna para usar hardware, valida con el montaje real las lecturas, sentido de cada motor, cero, límites, puerto y mapeo del TCP; deja la zona libre y comprueba el paro. Se conservó el controlador local, que inicia sin habilitar torque. El sistema anterior de visión independiente utilizaba signos y offsets distintos y habilitaba torque al iniciar. No se deben transferir sus calibraciones a ciegas. Tampoco se ha comprobado físicamente la integración de esta carpeta reorganizada.

## 4. Laboratorio

Consulta [actividades/README.md](actividades/README.md). Los archivos de las prácticas no dependen del Teach Pendant salvo que el propio procedimiento lo requiera. Los scripts de diagnóstico y las diferentes rutinas no deben ejecutarse simultáneamente sobre el mismo robot.

## 5. Prueba independiente de visión

`pincher_vision/aproximar_union.py` mantiene la lógica original de ensayos separados de la interfaz. Su cálculo usa el modelo de estación (`baseFija_link` y `suction_tcp`), con su módulo específico `cinematica_inversa_vision.py`; no es otro Teach Pendant. La vista previa independiente exige dominio 23 según el código. Para probarla, cerrar antes los nodos de la configuración 42 y utilizar el dominio 23 en cámara y detector:

```bash
cd ~/ros2_lyrical/pincher_vision
source /opt/ros/lyrical/setup.bash
source ../phantom_ws/install/setup.bash
export ROS_DOMAIN_ID=23
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 aproximar_union.py --ensayo-real --desde-cero --pieza union
```

Este modo sirve para revisar la trayectoria en RViz, sin enviar movimiento al brazo. No usar el modo físico del ensayo independiente hasta validar su calibración contra el controlador consolidado. Véase [guía de visión](pincher_vision/README.md) para los conceptos y parámetros del detector.

## 6. Organización y alcance

Consulta [documentacion/CAMBIOS.md](documentacion/CAMBIOS.md) para conocer qué fue recuperado, movido y descartado. Esta es una copia limpia, no un cambio aplicado directamente al repositorio GitHub; el historial permanece en el ZIP original.
