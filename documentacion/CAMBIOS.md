# Registro de reorganización

## Fuentes seleccionadas

- **Teach Pendant:** `Proyecto-Robotica/teach_pendant/control_integral_auto_real_fluido.py` (15-dic-2026, 15:53:08), idéntico a la copia en `phantom_ws/actividades/`. Se conservó byte por byte bajo el nombre estable `teach_pendant/teach_pendant.py`. También se conservó su configuración original.
- **Controlador operativo:** `phantom_ws/src/pincher_control/` local. Incluye el adaptador articular, controlador con torque inicialmente deshabilitado y configuración de signos positivos utilizada por la copia local. No se fusionaron a ciegas parámetros físicos de la copia Proyecto-Robotica (signos negativos en su YAML y offsets del controlador).
- **Modelo del gemelo:** `phantom_ws/src/phantomx_pincher_description/` local, con las modificaciones de diciembre en URDF/RViz.
- **Modelo de estación:** `Proyecto-Robotica/phantom_ws/src/pincher_description/` más completo, con ventosa, mallas y sistema de referencia usado por el módulo independiente de visión.
- **Launch:** se conservó la versión de proyecto de `pincher_system.launch.py`, que añade la opción de ventosa; se declaró el argumento `use_suction_cup` que el launch de descripción ya leía.
- **Actividad 12:** el archivo local `cinematica_inversa.py` había pasado a ser una GUI y ya no exportaba las funciones usadas por `actividad_12.py`. Se recuperó su versión analítica original del commit `28d3de6` del historial incluido en el ZIP. Usa L1=129.77, L2=104.74, L3=104.50 y L4=73.54 mm.
- **Cinemática de visión:** se preservó la implementación de `Inversa/phantom_ws/actividades/cinematica_inversa.py` como `pincher_vision/cinematica_inversa_vision.py`, porque usa otras medidas, referencias y la ventosa. Se corrigió únicamente la importación en `aproximar_union.py` para que ya no dependa de Inversa.
- **Kit:** copia original de referencia con monografía, archivos y modelos. Se agregó COLCON_IGNORE para evitar que colcon descubra otra copia del paquete de descripción.
- **Prácticas:** reunidas bajo actividades. Se preservaron mediciones CSV, imágenes, poses YAML y audio. `control_teach.py` se conserva por ser controlador de protocolo específico para la actividad 13, no una versión del Teach Pendant.
- **Diagnóstico:** se mantuvieron el escáner del paquete, comprobación de motores, lectura de posiciones y receptor de visión independiente. Tienen finalidades distintas.

## Archivos y carpetas retirados de la copia limpia

- Las copias redundantes del workspace bajo Proyecto-Robotica e Inversa.
- Las versiones anteriores de la interfaz: `control_integral_phantom.py`, `control_integral_vision.py`, `control_integral_auto.py`, `control_integral_auto_real.py` y la interfaz GUI anterior de cinemática inversa. Sus funciones vigentes corresponden al programa final.
- Los archivos `.bak` de experimentos anteriores, instalados de colcon, archivos compilados y cachés.
- Los metadatos Git anidados y los README antiguos de ejecución general, sustituidos por instrucciones consistentes con el árbol nuevo. El historial y los archivos retirados siguen disponibles en la copia original.
- No se incluyeron archivos que no existían en el ZIP. No se localizaron, entre otros, los programas de interpolación quíntica y trazado de la actividad 14.

## Verificación y límites

Se revisaron los archivos de fuentes, la sintaxis de Python, los nombres de los paquetes y las importaciones locales recuperadas. El ambiente de preparación no tiene ROS 2 Lyrical ni el robot; no se realizó compilación colcon ni prueba física. Recompila y valida en simulación antes de sustituir tu carpeta de trabajo.
