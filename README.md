# Proyecto de Robótica · Etapa 1

El módulo de visión del PhantomX Pincher P1 reconoce codos de 90°, tees y uniones rectas de PVC de ½ pulgada. Estima un punto por pieza para estudiar su separación o preposicionamiento. El nodo publica observaciones en ROS 2 Lyrical. El movimiento del brazo se integra por separado.

**[Guía completa de instalación, uso y calibración](pincher_vision/README.md)**

| Archivo | Función |
| --- | --- |
| [vision.py](pincher_vision/vision.py) | Recibe imágenes, detecta piezas, dibuja resultados y publica datos. |
| [config.yaml](pincher_vision/config.yaml) | Define altura, referencia carta, compensaciones por pieza y transformación a la base. |
| [plantillas.json](pincher_vision/plantillas.json) | Guarda las siluetas de referencia y el umbral de segmentación. |

Con ROS y las dependencias instaladas, inicia la cámara en una terminal. Sustituye la ruta por la que corresponda a la Logitech.

```bash
source /opt/ros/lyrical/setup.bash
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:=/dev/video2 -p 'image_size:=[640,480]' -p pixel_format:=YUYV
```

En otra terminal, desde la raíz del repositorio, prueba el reconocimiento en píxeles.

```bash
source /opt/ros/lyrical/setup.bash
python3 pincher_vision/vision.py
```

Para reproducir el montaje provisional de 620 mm usa `python3 pincher_vision/vision.py --carta`. Si cambió la instalación, sigue la [calibración en el laboratorio](pincher_vision/README.md#calibración-en-el-laboratorio). El origen provisional es el centro de la imagen. El controlador debe comprobar que recibe coordenadas válidas en `link0` antes de usarlas.
