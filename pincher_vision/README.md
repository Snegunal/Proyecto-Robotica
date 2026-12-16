> **Nota de reorganización:** esta guía conserva la explicación técnica del desarrollo original. Para ejecutar el sistema actual con el Teach Pendant utiliza el [README principal](../README.md) y dominio 42. Las instrucciones de aproximación independiente con dominio 23 corresponden a un ensayo alternativo del proyecto; utiliza solo simulación hasta validar el modelo, referencias y configuración física del controlador consolidado. No ejecutes ambos controladores ni ambos métodos de mando simultáneamente.

# Visión del Pincher P1 · Etapa 1

Para ejecutar el sistema completo y ver el estado actual, consulta el [README del proyecto](../README.md). Las instrucciones de hoja carta y de `link0` describen el montaje anterior. Para operar con la ventosa usa el [montaje de 655 mm](#montaje-final-con-tablero-de-99-mm), que publica en `baseFija_link`.

El nodo Python reconoce codos de 90°, tees y uniones de PVC de ½ pulgada por la forma de su contorno. Recibe imágenes de una Logitech USB, marca una referencia interior y devuelve todas las observaciones del cuadro. La pinza necesita validación adicional de orientación, altura, contacto y alcance.

## Instalación

Entorno usado con Ubuntu 26.04, ROS 2 Lyrical, Python del sistema y una cámara USB UVC. Se requiere una sesión gráfica para la ventana de OpenCV. Con ROS ya instalado y su repositorio APT habilitado, ejecuta lo siguiente.

```bash
sudo apt update
sudo apt install v4l-utils ros-lyrical-v4l2-camera ros-lyrical-rqt-image-view \
  ros-lyrical-cv-bridge ros-lyrical-rclpy ros-lyrical-sensor-msgs \
  ros-lyrical-std-msgs python3-opencv python3-numpy python3-yaml
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video2 --list-formats-ext
```

Identifica el dispositivo de captura que ofrece YUYV a 640 × 480. La Logitech del ensayo aparece como UVC Camera (046d:0825) en /dev/video2. La numeración puede cambiar al reconectar. El script se ejecuta directamente con Python, sin compilar con colcon.

## Puesta en marcha

Fija la cámara mirando hacia abajo. Usa fondo oscuro mate, iluminación uniforme y accesorios claros, acostados, separados y visibles por completo. Mantén libre la zona mientras tomas referencias.

**Terminal 1 · Cámara.** Si ya recibes /image_raw, conserva ese proceso activo.

```bash
source /opt/ros/lyrical/setup.bash
ros2 run v4l2_camera v4l2_camera_node --ros-args \
  -p video_device:=/dev/video2 -p 'image_size:=[640,480]' -p pixel_format:=YUYV
```

**Terminal 2 · Detector.** Desde la raíz del repositorio entra al módulo. Todos los ejemplos posteriores de Python se ejecutan desde esa carpeta.

```bash
source /opt/ros/lyrical/setup.bash
cd pincher_vision
python3 vision.py
```

**Terminal 3 · Comprobación.** El primer comando muestra un mensaje. El segundo mide la frecuencia hasta pulsar Ctrl+C. Para ver la imagen original, abre el visor y selecciona /image_raw.

```bash
source /opt/ros/lyrical/setup.bash
ros2 topic echo /pincher/vision/piezas --once
ros2 topic hz /image_raw
ros2 run rqt_image_view rqt_image_view
```

### Controles y archivos locales

| Acción | Resultado |
| --- | --- |
| Ajustar Umbral | Separa las zonas claras del fondo. Comienza en 75 con las plantillas del repositorio. |
| Clic izquierdo | Imprime el píxel y, si está dentro del área calibrada, las coordenadas del plano de la mesa. |
| 1, 2 o 3 | Sustituye la plantilla local de codo, tee o unión acostada, respectivamente. Deja una sola pieza y verifica antes su contorno. |
| s | Guarda una captura PNG sin anotaciones. |
| q | Cierra el detector. Detén la cámara por separado con Ctrl+C. |

La cruz roja marca el punto candidato. Verde indica clase reconocida y acostada. Naranja indica una detección incierta, modelos incompletos o una unión de pie. El contorno azul delimita la zona con conversión métrica. Fuera de ella se conservan los píxeles.

El directorio predeterminado es `~/.ros/pincher_vision/`. Las capturas se llaman `captura_<tiempo>.png`. Al guardar una plantilla se escribe `modelos.json` con las formas y el umbral activo. Este archivo tiene prioridad sobre `plantillas.json`. Para probar las plantillas originales sin perder muestras personales, indica una carpeta nueva con `python3 vision.py --datos /tmp/pincher_prueba`. Si renuevas las tres muestras, deja el mismo umbral durante la sesión.

## Modos de coordenadas

Elige un solo modo por ejecución. Los parámetros se leen al iniciar. Sal con q y vuelve a ejecutar después de editar el YAML.

| Comando | Referencia y finalidad |
| --- | --- |
| `python3 vision.py` | Píxeles desde la esquina superior izquierda. u aumenta hacia la derecha y v hacia abajo. |
| `python3 vision.py --carta` | Milímetros en el plano provisional de la hoja. La cruz azul en (320, 240) corresponde a (0, 0). X crece hacia la derecha de la hoja e Y hacia arriba. |
| `python3 vision.py --robot --config config.local.yaml` | Aplica la compensación y la transformación medida a link0. Requiere robot.medido en true. |
| `python3 vision.py --esquinas '…'` | Calcula directamente la homografía a link0 con cuatro correspondencias medidas. Este modo usa exclusivamente los puntos suministrados. |

## Calibración en el laboratorio

### 1. Preparar una configuración local

```bash
cp -n config.yaml config.local.yaml
python3 vision.py --carta --config config.local.yaml
```

La copia local está excluida de Git. Los valores incluidos reproducen la toma provisional con la Logitech a 620 mm y una hoja carta vertical de 215,9 × 279,4 mm. La carpeta bajo la hoja pudo elevar una esquina hasta 5 mm. Para una nueva referencia, usa una hoja plana directamente sobre la superficie.

### 2. Ajustar la altura o renovar la referencia

Si únicamente elevas o bajas la cámara perpendicularmente, conserva la óptica, orientación y encuadre lateral. Mide desde el lente hasta la mesa y ajusta `camara.altura_mm`. Conserva `altura_referencia_mm` con la altura de la foto de calibración. Por ejemplo, para bajar de 620 a 500 mm, escribe 500 en la altura actual y conserva 620 en la referencia. Es una aproximación que debe comprobarse con distancias conocidas.

Si cambian la inclinación, el zoom, la posición lateral o la cámara, vuelve a tomar las referencias.

1. Coloca la hoja en vertical rodeando el centro de la imagen. Alinea los bordes con los ejes deseados y deja visibles las cuatro esquinas.
2. Ejecuta `python3 vision.py`. Haz clic en las esquinas superior izquierda, superior derecha, inferior derecha e inferior izquierda, en ese orden. Copia los pares [u, v] de la terminal en `camara.esquinas_px`.
3. Escribe la altura medida en **ambos** campos de altura de cámara. Si cambió la relación con la base, restablece `robot.medido: false`.
4. Retira la hoja y reinicia con `--carta --config config.local.yaml`. Comprueba los clics con una regla en el centro y cerca de los bordes. El programa mantiene 640 × 480 y limita XY al cuadrilátero de referencia.

### 3. Entender los parámetros

| Campo de config.yaml | Qué mide |
| --- | --- |
| camara.altura_mm | Distancia H del lente a la mesa en mm. |
| camara.altura_referencia_mm | Distancia H₀ al capturar las esquinas. |
| camara.esquinas_px | Cuatro pares ordenados que determinan la homografía. La escala se deduce de la hoja. |
| altura_efectiva_mm.codo, tee, union | Altura h del plano visual representativo de cada pieza sobre la mesa. El valor inicial 0 deja la medición sobre la mesa. Debe ser menor que H. |
| robot.offset_x_mm, robot.offset_y_mm | Coordenadas en link0 del origen provisional, en mm. |
| robot.rotacion_deg | Ángulo antihorario desde +X de link0 hasta +X de la hoja, en grados, visto desde arriba. |
| robot.medido | Activa el uso de la transformación medida con --robot. |

La homografía convierte el píxel al plano de la hoja y se resta la proyección de (320, 240). Se multiplica el resultado por **(H − h) / H₀**. La altura efectiva aproxima la superficie observada en el punto detectado. No equivale necesariamente al diámetro exterior ni a la altura de cierre del gripper. Un clic manual usa h = 0. El modelo supone planos paralelos y cámara aproximadamente cenital. La homografía no corrige distorsión radial.

### 4. Vincular con la base del Pincher

Mide la posición del origen provisional en link0 y la dirección del eje X de la hoja respecto al robot. Configura los dos desplazamientos, el ángulo y finalmente `medido: true`. Ejecuta `python3 vision.py --robot --config config.local.yaml`. El programa calcula **p_base = R(ángulo) · p_corregido + desplazamiento**. El ángulo corresponde a los sistemas de referencia. La orientación individual de cada accesorio aún queda pendiente.

Otra opción es medir directamente cuatro puntos coplanares en link0. Cada fila contiene [u, v, x_mm, y_mm]. Este ejemplo es ficticio y solo ilustra el formato.

```bash
python3 vision.py --esquinas '[[100,80,100,80],[500,80,300,80],[500,400,300,-80],[100,400,100,-80]]'
```

Ordena las referencias alrededor del perímetro, formando un cuadrilátero convexo. Esta ruta ya entrega milímetros en link0, por lo que omite los ajustes del YAML. Comprueba ambos métodos con puntos independientes antes de utilizar las coordenadas en el robot.

## Algoritmo y funciones de vision.py

1. `contornos` convierte a gris, aplica el umbral y una apertura de 3 × 3. Conserva regiones desde 300 píxeles cuadrados hasta 35 % del cuadro y descarta recortes en el borde.
2. `silueta` normaliza el tamaño en una máscara de 65 × 65. `banco` genera variantes cada 5°. `clasificar` compara cada clase por intersección sobre unión (IoU). Exige al menos 0,82 y una ventaja de 0,055 sobre la segunda clase. La similitud es geométrica, sin interpretación probabilística.
3. `es_anillo` busca un contorno casi circular con centro oscuro. En este conjunto de piezas se interpreta como unión de pie. Se publica el centro visual del anillo, sin punto métrico de agarre.
4. `punto_interior` selecciona un píxel cercano al centroide entre los que conservan al menos el 80 % de la máxima distancia al borde. Ayuda a evitar el hueco exterior del codo.
5. `calibracion`, `mapas_carta` y `posicion` construyen y aplican los mapas métricos. `detectar` reúne la observación. `Vision` gestiona ROS, la ventana y el aviso por pérdida de imagen.

## Interfaz para el nodo de movimiento

Entrada **/image_raw**, tipo `sensor_msgs/msg/Image`, QoS de sensores. Salida **/pincher/vision/piezas**, tipo `std_msgs/msg/String`. Lee el campo data con `json.loads(msg.data)`. Ejemplo reducido a una detección de la sesión provisional.

```json
{
  "estado": "detecciones",
  "marco_xy": "centro_imagen_provisional",
  "piezas": [
    {
      "clase": "tee",
      "postura": "acostada",
      "similitud": 0.902,
      "uv_px": [453, 135],
      "xy_mm": [96.8, 80.0],
      "requiere_reorientacion": false
    }
  ]
}
```

- **estado** admite detecciones, sin_piezas o sin_imagen tras más de dos segundos sin cuadros. En los últimos dos casos se envía una lista vacía. Descarta observaciones anteriores si se pierde la cámara o se interrumpe la recepción.
- **marco_xy** admite null, centro_imagen_provisional, link0 o baseFija_link. El script actual de movimiento exige baseFija_link, detección reciente, clase conocida, postura acostada, requiere_reorientacion en false y xy_mm válido. Confirma además alcance y condiciones de agarre.
- **clase** puede ser codo, tee, union, incierta o sin_modelos. **xy_mm** es null sin calibración, fuera del cuadrilátero, con clase dudosa o con la unión de pie. En este último caso postura es de_pie y requiere_reorientacion es true.
- **piezas** describe el cuadro actual. El orden puede cambiar entre imágenes. Contar cada mensaje como una pieza nueva duplicaría el inventario.

## Ensayos y solución de problemas

En las 46 capturas de la sesión inicial se usaron como plantillas la 1 (tee), 11 (codo) y 21 (unión), ordenadas por nombre. Las otras 43 incluyen 28 piezas individuales acostadas, 5 uniones de pie, 9 escenas con las tres clases y un fondo vacío. Coincidieron las cantidades y clases esperadas en estas imágenes. Se ajustó el umbral en la misma sesión. Falta medir el rendimiento en una sesión independiente.

Para validar posición, compara varias referencias medidas en el centro y extremos del área. Calcula el error en mm como la raíz de la suma de los cuadrados de las diferencias X e Y. Registra media y máximo, clase, iluminación, altura, capturas y rechazos. Compara el máximo con la tolerancia de la pinza.

| Síntoma | Comprobación |
| --- | --- |
| Sin video | Verifica dispositivo, /image_raw y resolución. Cierra otras aplicaciones que abran la cámara directamente. |
| Aviso de calibración YAML del controlador | La calibración intrínseca de la cámara se gestiona aparte de la homografía de mesa. Comprueba que sigan llegando cuadros. |
| Dos piezas aparecen como una | Sepáralas, elimina sombras y revisa el umbral. |
| Posiciones en píxeles | Comprueba modo, zona delimitada, clase y postura. |
| Error creciente hacia los bordes | Revisa altura, perspectiva, distorsión de lente y posición de las esquinas. |

## Montaje final con tablero de 99 mm

Con la Logitech fija a 655 mm y publicando a 640 × 480, ejecuta:

```bash
python3 vision.py --tablero montaje_655.yaml
```

La homografía toma el borde junto al «5» como X = 25 mm y el centro del ancho del tablero como Y = 0. +X apunta arriba y +Y a la izquierda. Edita `tablero.x_borde_mm` si cambia la medida del borde al origen. Reinicia el nodo para leer los cambios. La altura guardada describe el montaje calibrado. Si se mueve la cámara, mide nuevas esquinas y ajusta el círculo.

El nodo publica en `baseFija_link`. La zona circular permite ignorar detecciones cuyo punto cae fuera del área de recogida. Parte del círculo queda fuera del cuadrado de referencia. Comprueba esas posiciones con puntos medidos antes de utilizarlas en el brazo. La homografía mide sobre el plano de la mesa y falta medir Z para el agarre.

### Aproximación simulada a una unión

Con `--tablero montaje_655.yaml`, deja una sola unión acostada dentro del círculo.
Arranca el controlador principal con `use_hardware:=false motor_model:=ax12a`.
En otra terminal con ROS cargado, ejecuta `python3 aproximar_union.py`.
La prueba lee un objetivo de visión y un estado articular. Calcula una consigna
para simulación únicamente si la inversa encuentra una solución válida.
El script imprime la consigna para revisarla y no publica comandos.

La cara superior del círculo verde está a Z = 6 mm en baseFija_link.
Los 655 mm del montaje de cámara se midieron desde esa superficie.
Con 60 mm de aproximación sobre el círculo, el objetivo inicial es Z = 66 mm. Puedes cambiar esas medidas con `--z-mesa-mm` y
`--aproximacion-mm`. La inclinación geométrica inicial es 180°, ajustable con
`--phi-deg`. Si los límites impiden resolver el objetivo, prueba una posición
distinta y comprueba los límites y ceros reales antes de considerar cambios.


Para observar una aproximación geométrica aunque exceda los límites, ejecuta
`python3 aproximar_union.py --ver-recorrido`. Se abre una ventana nueva de RViz
con **Fixed Frame** en `world` y el modelo animado ya configurado.
Si solo están activos la cámara y el detector, usa
`python3 aproximar_union.py --ver-recorrido --desde-cero` para animar desde
cero grados sin depender de `/joint_states`. La vista
previa publica sus propias articulaciones y sus nombres de marcos ya vienen en
el URDF. El marcador opcional se publica en `/pincher/recorrido_preview`.

Para ejecutar una consigna válida por la vía normal del controlador, usa
`python3 aproximar_union.py` sin opciones. Si imprime un comando para
`/pincher/command`, úsalo únicamente con `use_hardware:=false`. En ese caso,
usa el RobotModel original y conserva `world`.

### Modelo con ventosa

La vista previa usa el modelo con ventosa. En el lanzamiento normal del Pincher,
actívala con `use_suction_cup:=true`. El URDF incorpora el acople y la ventosa
del modelo de Inversa y expone el contacto como `suction_tcp`. Conserva la
referencia histórica `tool` para la pinza de dos dedos. La aproximación ya
apunta a `suction_tcp` con un desplazamiento nominal de 148,75 mm axial y
−20 mm radial desde la muñeca. Verifica el centro de contacto en el montaje
físico antes de usar la aproximación para el agarre por vacío.
El URDF y la vista previa no controlan la bomba.

Para disparar una sola aproximación en la vista previa, usa
`python3 aproximar_union.py --ver-recorrido --desde-cero --con-tecla`.
Pulsa Enter en la terminal del script. Este espera una detección después de
la tecla, abre RViz y mantiene la postura final. Para volver a probar, cierra
esa vista previa y ejecuta de nuevo el comando.


### Ensayar la aproximación vertical en RViz

Con cámara, detector y estado articular en `ROS_DOMAIN_ID=23`, ejecuta
`python3 aproximar_union.py --ensayo-real`. RViz abre con la postura
reportada por el brazo. Cuando veas el modelo, pulsa Enter en la terminal.
La aplicación toma otra detección y ensaya la aproximación a Z = 66 mm con
phi = 180°. Si hay solución geométrica fuera de límites, la anima e imprime
las articulaciones que exceden sus rangos. Esta prueba no mueve el brazo.
Después de revisar la trayectoria completa en RViz, cierra la vista previa.
Conserva la pieza y la postura inicial. Ejecuta `python3 aproximar_union.py
--robot-real` en el dominio 23 y pulsa Enter con el área despejada.
El controlador debe confirmar velocidad DYNAMIXEL 20 en los cinco motores.
Se envían pasos de hasta 5° y se esperan tres lecturas consecutivas en un
margen de 2° antes del siguiente paso. Los puntos intermedios de la subida
admiten 3° y dos lecturas consecutivas. El último punto conserva 2° y tres
lecturas. Si un tramo falla, se dejan de enviar
comandos. El primer Enter lleva a Z = 66 mm con phi = 180°. El segundo
baja 15 mm a Z = 51 mm con la misma inclinación. El tercero pide subir
150 mm a Z = 201 mm con X, Y fijos e inclinación variable. El programa
comprueba todos los tramos de la subida antes de enviar el primero. La prueba
no acciona la bomba.


### Seleccionar una tee o un codo

Coloca una sola tee acostada, comprueba que visión publique la clase `tee`
con coordenadas en milímetros. El objetivo se coloca en el centro del ramal perpendicular a la barra principal. Usa `--pieza tee` junto con `--ensayo-real`
o `--robot-real`. Para un codo acostado usa `--pieza codo`. Al omitir
`--pieza`, el script selecciona una unión.
La altura se sigue midiendo desde la superficie verde. Se debe confirmar
que el punto que estima la visión cae en una superficie adecuada para la
ventosa antes de usarlo como punto de agarre.
