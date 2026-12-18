# Proyecto final de Robótica Industrial — PhantomX Pincher P1

**Universidad Nacional de Colombia · Sede Bogotá**  
**Curso de Robótica | Semestre 2026-II | LabSIR**  
**Estación 1: recepción, identificación y clasificación de accesorios de PVC**

![Fotografía general de la estación 1 con el PhantomX Pincher P1, cámara cenital, tablero de recogida y herramienta de vacío](imagenes/estacion_pincher_p1.jpg)

*Figura 1. Montaje físico de la estación. Incorporar una fotografía propia que permita identificar el robot, la cámara y la superficie de trabajo.*

## Integrantes

- Daniel Alberto Rodriguez Porras
- Emmanuel Bonilla Mitrotti
- Juan David Saldana Estupinan
- Samuel David Negrete Lancher
- Yeison Esteban Ortega Chacua

## Contenido

1. [Introducción y objetivos](#1-introducción-y-objetivos)
2. [Alcance dentro de la línea](#2-alcance-dentro-de-la-línea)
3. [Arquitectura del sistema y repositorio](#3-arquitectura-del-sistema-y-repositorio)
4. [Modelado del manipulador y herramienta](#4-modelado-del-manipulador-y-herramienta)
5. [Cinemática directa e inversa](#5-cinemática-directa-e-inversa)
6. [Planificación de trayectorias](#6-planificación-de-trayectorias)
7. [Control de los actuadores](#7-control-de-los-actuadores)
8. [Visión artificial](#8-visión-artificial)
9. [Calibración y localización](#9-calibración-y-localización)
10. [Teach Pendant y gemelo digital](#10-teach-pendant-y-gemelo-digital)
11. [Sistema de vacío](#11-sistema-de-vacío)
12. [Integración y secuencia automática](#12-integración-y-secuencia-automática)
13. [Pruebas y resultados](#13-pruebas-y-resultados)
14. [Oportunidades de mejora](#14-oportunidades-de-mejora)
15. [Instalación, ejecución y operación](#15-instalación-ejecución-y-operación)
16. [Conclusiones](#16-conclusiones)
17. [Documentación, referencias y contribuciones](#17-documentación-referencias-y-contribuciones)

## 1. Introducción y objetivos

El proyecto final del curso plantea la clasificación y el ensamblaje colaborativo de tuberías de PVC mediante una línea con cuatro estaciones interdependientes. Cada estación combina un robot industrial con un manipulador PhantomX Pincher X100 para desarrollar tareas complementarias.

Este repositorio documenta el desarrollo del **Pincher P1**, asociado a la estación de recepción y clasificación de accesorios. El sistema integra percepción mediante cámara, localización cartesiana, modelado cinemático, planificación de movimientos, control articular, una interfaz de operación y una herramienta de recogida por vacío. ROS 2 permite conectar estos módulos y separar las funciones de percepción, planificación, visualización y actuación.

### Objetivo general

Desarrollar e integrar un sistema de percepción y control para el manipulador PhantomX Pincher P1, capaz de identificar accesorios de PVC de ½ pulgada, estimar su ubicación y planificar movimientos para aproximarse, recoger y retirar una pieza, como aporte a la estación de clasificación de la línea.

### Objetivos específicos

- Representar la geometría y la herramienta del robot mediante un modelo URDF/Xacro, con sus sistemas de referencia.
- Describir la cinemática directa e inversa y generar trayectorias articulares y cartesianas continuas.
- Establecer la comunicación con los actuadores DYNAMIXEL AX-12A y supervisar su posición medida.
- Reconocer codos, uniones y tees mediante procesamiento de imágenes y convertir sus ubicaciones a coordenadas métricas.
- Desarrollar un Teach Pendant que integre el mando manual, la enseñanza de poses, la percepción, la simulación y la ejecución de planes reales.
- Evaluar la aproximación, el agarre por vacío y las poses de entrega, identificando las restricciones y las validaciones pendientes para la transferencia entre estaciones.

## 2. Alcance dentro de la línea

El flujo general propuesto en el [enunciado del proyecto](documentacion/Proyecto_Final_Robotica_2026-II.pdf) es el siguiente:

| Estación | Robot industrial | Robot auxiliar | Función prevista |
|---|---|---|---|
| 1 | ABB IRB 140 «Caín» | Pincher P1 | Identificación, preseparación y clasificación de accesorios. |
| 2 | Epson T3 401S «Junior» | Pincher P2 | Orientación y preparación de un kit según la receta. |
| 3 | Yaskawa Motoman MH6 | Pincher P3 | Inserción o transferencia de componentes con útiles de sujeción. |
| 4 | ABB IRB 140 «Abel» | Pincher P4 | Inspección, aceptación o rechazo y entrega final. |

![Diagrama de las cuatro estaciones de la línea y ubicación de P1 en la etapa de clasificación](imagenes/flujo_linea_cuatro_estaciones.png)

*Figura 2. Incorporar el esquema de la línea completa que indique el flujo físico de material y las responsabilidades de cada estación.*

La línea contempla el modo C de clasificación (receta C0) y el modo E de clasificación con ensamblaje (E1 lineal, E2 en L y E3 en T). La tarea local de P1 corresponde a facilitar la recogida o el preposicionamiento de una pieza reconocida, de manera que pueda ser entregada a la zona de intercambio de la estación.

**Alcance de esta entrega:** se documenta el subsistema P1, no la programación del ABB Caín ni de las otras estaciones. El programa permite seleccionar una clase, localizar una pieza, planificar la aproximación, recogida, elevación y retirada, y enseñar posiciones de entrega. La prueba de la bomba fue independiente. La transferencia integral, la confirmación de agarre y liberación, el inventario coordinado, la autorización de zonas y la HMI global por receta requieren validación adicional. No se presentan como funciones ya demostradas de este repositorio.

## 3. Arquitectura del sistema y repositorio

### 3.1. Equipos y herramientas

| Recurso | Función |
|---|---|
| PhantomX Pincher X100 | Manipulador de cuatro articulaciones rotacionales para posicionar e inclinar el TCP. |
| Servomotores DYNAMIXEL AX-12A | Actuación articular y medida de la posición. |
| Adaptador USB–DYNAMIXEL | Comunicación serie con el bus de actuadores. |
| Cámara Logitech USB UVC | Captura cenital de imágenes de 640 × 480 píxeles. |
| Computador con Ubuntu y ROS 2 Lyrical | Ejecución de la interfaz, visión, controlador y visualización. |
| Raspberry Pi, driver y bomba de vacío | Prueba aislada del accionamiento de la ventosa. |
| Python, NumPy, SciPy y OpenCV | Cinemática, optimización, interpolación y procesamiento de imágenes. |
| Tkinter y RViz 2 | Interfaz de operación y representación del modelo cinemático. |

### 3.2. Arquitectura de comunicaciones

ROS 2 desacopla los programas mediante tópicos y servicios. El Teach Pendant coordina los movimientos: recibe detecciones, calcula configuraciones y trayectorias, publica referencias de posición y recibe el estado de los ejes reales.

```mermaid
flowchart TD
    CAM["Cámara Logitech"] --> V4L["v4l2_camera"]
    V4L -->|/image_raw| VIS["pincher_vision · OpenCV"]
    V4L -->|/image_raw| HMI["Teach Pendant"]
    VIS -->|/pincher/vision/piezas| HMI
    HMI -->|/pincher/command| CTRL["pincher_controller · DYNAMIXEL SDK"]
    CTRL -->|/pincher/joint_states_raw| HMI
    HMI -->|/pincher/torque_enable| CTRL
    CTRL <-->|Bus serie| ROBOT["Manipulador AX-12A"]
    HMI -->|/joint_states| RSP["robot_state_publisher"]
    RSP -->|/tf y /tf_static| RVIZ["RViz 2"]
    RSP -->|/robot_description| RVIZ
    HMI -. integración por validar .-> VAC["Raspberry Pi · control de vacío"]
    VAC --> PUMP["Driver, bomba y ventosa"]
```

![Grafo de comunicaciones ROS 2 obtenido durante la ejecución del sistema y anotaciones de nodos y tópicos](imagenes/grafo_ros2.png)

*Figura 3. Incorporar captura del grafo ROS 2 real (por ejemplo, rqt_graph), indicando que el vacío se probó de manera aislada si no aparece conectado.*

| Tópico o servicio | Tipo | Emisor → receptor | Función |
|---|---|---|---|
| `/image_raw` | `sensor_msgs/msg/Image` | Cámara → visión y Teach Pendant | Imagen de entrada. |
| `/pincher/vision/piezas` | `std_msgs/msg/String` | Visión → Teach Pendant | JSON con clase, postura, similitud y coordenadas XY. |
| `/pincher/command` | `sensor_msgs/msg/JointState` | Teach Pendant → controlador | Nombres de articulaciones y posiciones deseadas en radianes. |
| `/pincher/joint_states_raw` | `sensor_msgs/msg/JointState` | Controlador → Teach Pendant | Posiciones articulares medidas; corresponde al remapeo del tópico de salida del controlador. |
| `/joint_states` | `sensor_msgs/msg/JointState` | Teach Pendant → robot_state_publisher | Estados para el modelo virtual. |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | robot_state_publisher → RViz | Transformaciones de los eslabones. |
| `/robot_description` | `std_msgs/msg/String` | robot_state_publisher → RViz | Descripción del robot. |
| `/pincher/torque_enable` | `std_srvs/srv/SetBool` | Teach Pendant → controlador | Solicitud de habilitar o deshabilitar torque con respuesta de éxito o fallo. |
| `/pincher/status` | `std_msgs/msg/String` | Controlador | Mensajes de estado. |
| `/pincher/profile_velocity` | `std_msgs/msg/UInt32` | Cliente de diagnóstico/control → controlador | Ajuste de velocidad cruda del actuador. |
| `/pincher/home`, `/pincher/software_stop` | `std_srvs/srv/Trigger` | Cliente → controlador | Servicios disponibles en el nodo para acciones discretas. |

El mando de posición se publica repetidamente como tópico (periodo nominal de 50 ms). La habilitación de torque se maneja como servicio porque corresponde a una solicitud puntual cuya respuesta debe comprobarse. Una interfaz equivalente ON/OFF para el vacío fue considerada, pero no está integrada al Teach Pendant publicado; no se debe interpretar el grafo conceptual como una implementación confirmada de ese servicio.

Los procesos locales emplean `ROS_DOMAIN_ID=42` y `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Esta configuración limita el descubrimiento al mismo computador. Una Raspberry Pi separada necesita un mecanismo de conexión adecuado; no basta con compartir el identificador de dominio si se mantiene el descubrimiento local.

### 3.3. Organización actual del repositorio

```text
Proyecto-Robotica/
├── documentacion/                  # Enunciado, registro de cambios y TF
├── imagenes/                       # Fotografías, capturas y diagramas del README
├── phantom_ws/
│   ├── diagnostico/
│   └── src/
│       ├── pincher_control/
│       ├── pincher_description/
│       └── phantomx_pincher_description/
├── pincher_vision/
│   ├── vision.py
│   ├── config.yaml
│   ├── montaje_655.yaml
│   ├── plantillas.json
│   ├── cinematica_inversa_vision.py
│   ├── aproximar_union.py
│   ├── receptor_vision.py
│   └── README.md
├── teach_pendant/
│   ├── teach_pendant.py
│   └── limites_phantom.json
├── CONTEXTO_IA.md                  # Contexto histórico del desarrollo
├── COLCON_IGNORE
├── .gitignore
├── Proyecto Final Robótica 2026-II.pdf
└── README.md
```

El único workspace operativo es `phantom_ws`. El programa que integra los subsistemas es [teach_pendant.py](teach_pendant/teach_pendant.py), anteriormente denominado `control_integral_auto_real_fluido.py`. Los archivos de poses y compensaciones que se generan durante la operación son locales al montaje, por lo que deben verificarse antes de reutilizarlos.

## 4. Modelado del manipulador y herramienta

### 4.1. Configuración mecánica

El P1 es un manipulador serial con cuatro grados de libertad de posicionamiento y orientación restringida. Sus articulaciones son base (`waist`), hombro (`shoulder`), codo (`elbow`) y muñeca (`wrist`). El controlador puede gestionar un quinto canal `gripper`, pero las trayectorias del Teach Pendant sólo utilizan los cuatro ejes del brazo; el efector empleado para esta tarea es una ventosa.

![Fotografía del manipulador real con flechas que identifiquen la base, hombro, codo, muñeca y ventosa](imagenes/articulaciones_pincher.jpg)

*Figura 4. Identificar los cuatro ejes activos y el punto central de la herramienta (TCP) sobre el montaje real.*

### 4.2. Descripción URDF y Xacro

El URDF (Unified Robot Description Format) define eslabones, uniones, ejes de giro, transformaciones entre coordenadas y geometrías. Xacro facilita la generación paramétrica de ese modelo. En este proyecto se conservaron dos paquetes de descripción con finalidades diferenciadas:

- [phantomx_pincher_description](phantom_ws/src/phantomx_pincher_description/): descripción utilizada por el Teach Pendant y el modelo RViz; contiene URDF/Xacro, mallas, configuración y lanzamientos.
- [pincher_description](phantom_ws/src/pincher_description/): descripción adicional de la estación, empleada en el desarrollo geométrico y el ensayo independiente de aproximación.

El Teach Pendant genera el modelo mediante [phantomx_pincher.urdf.xacro](phantom_ws/src/phantomx_pincher_description/urdf/phantomx_pincher.urdf.xacro), con `use_suction_cup:=true` y `ros2_control:=false`. El modelo define la geometría de la ventosa y los marcos articulares, mientras que el control físico se realiza mediante el nodo DYNAMIXEL propio.

![Vista del URDF en RViz con ejes TF del robot, base, articulaciones y TCP en la ventosa](imagenes/urdf_marcos_tf.png)

*Figura 5. Captura del modelo en RViz con los marcos TF visibles. Puede complementarse con el [grafo TF existente](documentacion/TF/frames_2026-12-13_11.50.13.pdf).*

El modelo cinemático de planificación localiza automáticamente el enlace cuyo nombre termina en `end_effector`, recorre sus uniones hasta la base y extrae cuatro articulaciones activas. El modelo analítico independiente usa la referencia `baseFija_link` y el TCP `suction_tcp`. Los nombres y convenciones de ambos modelos no son intercambiables sin comprobar la transformación y la orientación de la herramienta.

### 4.3. Cambio de herramienta: pinza a ventosa

La ventosa permite buscar un contacto sobre la superficie de accesorios que no siempre son cómodos de sujetar con dos dedos. Se incorporó su geometría al modelo, junto con el acople, y se corrigió el TCP para que los cálculos no continúen apuntando a la punta de la pinza original.

En el modelo geométrico de [cinematica_inversa_vision.py](pincher_vision/cinematica_inversa_vision.py), las proyecciones nominales desde la muñeca son:

| Herramienta | Componente axial (mm) | Componente radial (mm) |
|---|---:|---:|
| Pinza original | 73,54 | 0 |
| Ventosa | 148,75 | −20 |

La diferencia vectorial entre ambos TCP tiene una magnitud aproximada de 77,8 mm. Esto muestra por qué no basta con ejecutar la misma inversa de la pinza después del cambio de herramienta: el punto de contacto y, por tanto, la posición que debe alcanzar la muñeca son distintos. Ese valor es una diferencia geométrica nominal, no una medición experimental del error de recogida.

![Comparación de los modelos de la pinza original y la ventosa, incluyendo el desplazamiento axial y radial del TCP](imagenes/comparacion_tcp_ventosa.png)

*Figura 6. Incorporar el esquema con las dimensiones y el montaje de la herramienta que sustentan los valores de la tabla.*

La geometría del CAD no garantiza el sellado, la carga admisible ni la ausencia de colisiones. El contacto real, la masa de la herramienta y los límites físicos deben verificarse experimentalmente.

## 5. Cinemática directa e inversa

### 5.1. Cinemática directa

La cinemática directa obtiene la posición y orientación de la herramienta a partir de la configuración articular:

$$
\mathbf{q}=\begin{bmatrix}q_1&q_2&q_3&q_4\end{bmatrix}^{T}
$$

$$
{}^{0}T_{TCP}(\mathbf{q})=\prod_{i=1}^{n}{}^{i-1}T_i(\mathbf{q})
=\begin{bmatrix}R(\mathbf{q}) & \mathbf{p}(\mathbf{q})\\0&1\end{bmatrix}
$$

El método `Model.fk()` del Teach Pendant lee las transformaciones fijas del URDF y las combina con la rotación de cada eje activo. El método `Model.pose()` extrae la posición del TCP y su inclinación en el plano radial del brazo, calculada mediante el eje Z de la herramienta. El objetivo cartesiano se expresa como $[x,y,z,\phi]^T$; no representa una orientación tridimensional arbitraria, pues el manipulador dispone de cuatro grados de libertad.

### 5.2. Cinemática inversa analítica

Durante el desarrollo se planteó una solución geométrica al problema inverso. Una vez fijada la posición del TCP y una inclinación de herramienta, se elimina el desplazamiento de la herramienta para encontrar la posición de la muñeca en el plano del brazo. El problema restante se resuelve mediante trigonometría y la ley de cosenos.

En el modelo independiente de visión se emplean $L_1=146$ mm, $L_2=L_3=99,5$ mm y un desplazamiento del eje de base $X_0=0,3125$ mm. Estos corresponden a ese modelo; no se deben mezclar directamente con las dimensiones de ejercicios anteriores.

Para una configuración de base orientada hacia el objetivo, se obtiene:

$$
r_T=\sqrt{(x-X_0)^2+y^2},\qquad q_1=\operatorname{atan2}(y,x-X_0)
$$

Sea $A$ la componente axial y $B$ la radial del TCP respecto a la muñeca. En la convención geométrica del script, $\phi_a=q_2+q_3+q_4$ se mide desde la vertical del modelo:

$$
a_1=A\sin\phi_a+B\cos\phi_a,\qquad
b_1=A\cos\phi_a-B\sin\phi_a
$$

$$
a_2=r_T-a_1,\qquad b_2=z-L_1-b_1,\qquad r_2=\sqrt{a_2^2+b_2^2}
$$

$$
D=\frac{r_2^2-L_2^2-L_3^2}{2L_2L_3},
\qquad q_3=\operatorname{atan2}(\pm\sqrt{1-D^2},D)
$$

$$
q_2=\operatorname{atan2}(a_2,b_2)-\operatorname{atan2}(L_3\sin q_3,L_2+L_3\cos q_3),
\qquad q_4=\phi_a-q_2-q_3
$$

Si $|D|>1$, esa rama no tiene solución real. En el código también se evalúa la alternativa de base opuesta con radio firmado, se comprueban límites y se compara la distancia a la configuración actual. Para la ventosa se sustituyen $A=148,75$ y $B=-20$ mm en las mismas proyecciones.

![Esquema geométrico de la inversa analítica con L1, L2, L3, proyecciones de ventosa, centro de muñeca y ángulos](imagenes/cinematica_inversa_analitica.png)

*Figura 7. Incorporar el diagrama y desarrollo matemático propio de la cinemática analítica, incluyendo la corrección por ventosa.*

Código asociado: [cinematica_inversa_vision.py](pincher_vision/cinematica_inversa_vision.py). Este archivo se conserva como desarrollo geométrico y se utiliza en el ensayo [aproximar_union.py](pincher_vision/aproximar_union.py), no como solucionador principal del Teach Pendant definitivo.

### 5.3. Cinemática inversa numérica

La versión integrada utiliza `scipy.optimize.least_squares` en el método `Model.ik()` de [teach_pendant.py](teach_pendant/teach_pendant.py). En vez de derivar una expresión cerrada para cada modificación de la geometría, se evalúa la cinemática directa obtenida del URDF y se buscan configuraciones que reduzcan el error entre la pose deseada y la calculada.

$$
\mathbf{r}(\mathbf{q})=
\begin{bmatrix}
x(\mathbf q)-x^*\\
y(\mathbf q)-y^*\\
z(\mathbf q)-z^*\\
0{,}10\,\mathrm{wrap}(\phi(\mathbf q)-\phi^*)
\end{bmatrix}
$$

$$
\mathbf q^*=\arg\min_{\mathbf q}\tfrac12\|\mathbf r(\mathbf q)\|^2
$$

Las posiciones se calculan internamente en metros y los ángulos en radianes. La interfaz presenta milímetros y grados. El factor 0,10 pondera el residual de orientación. El ángulo $\phi$ del Teach Pendant se extrae del eje de la herramienta y no debe confundirse directamente con $\phi_a$ del script analítico.

El solucionador puede iniciar desde hasta 50 semillas: la pose actual, el vector cero y 48 combinaciones de base, hombro y codo. Se conservan las soluciones que cumplen las tolerancias y se selecciona la más cercana a la configuración actual. La búsqueda puede finalizar antes si encuentra una candidata suficientemente próxima (norma de diferencia articular inferior a 8°). Usar múltiples semillas favorece explorar diferentes ramas; no significa obtener 50 soluciones distintas.

| Parámetro | Modo virtual | Modo real |
|---|---:|---:|
| Tolerancia cartesiana | 1 mm | 3 mm |
| Tolerancia de orientación | 1° | 3° |
| Límites en la optimización | No aplica límites físicos | Acotada por configuración física |

El Jacobiano del residual se aproxima numéricamente dentro del optimizador de SciPy; no se implementó un controlador diferencial de velocidades por inversión directa del Jacobiano. La solución se rechaza si no alcanza ambas tolerancias.

![Comparación de ramas de solución para un mismo objetivo y resultados del ensayo de semillas de la inversa numérica](imagenes/cinematica_inversa_numerica.png)

*Figura 8. Incorporar las configuraciones de codo/base encontradas y la comparación de convergencia presentada en la sustentación, identificando los objetivos, unidades y condiciones real/virtual.*

### 5.4. Análisis de la decisión de implementación

La inversa numérica permite reutilizar la geometría del URDF, aplicar restricciones configurables y seleccionar una solución próxima al estado inicial. Esto facilita la integración con el gemelo digital y el movimiento en secuencias. Sin embargo, requiere iteraciones, es sensible a las semillas y no garantiza encontrar todas las soluciones. La inversa analítica tiene la ventaja de explicitar las ramas y las condiciones geométricas de alcance, con menor coste de cálculo.

La solución analítica inicial sigue siendo un aporte técnico válido. En retrospectiva, habría sido conveniente comparar ambas implementaciones con los mismos sistemas de referencia, objetivos, límites y métricas antes de consolidar una de ellas. No se afirma que la numérica sea necesariamente superior, ni que fuera indispensable sustituir la analítica.

## 6. Planificación de trayectorias

Una vez definida la posición articular final, el movimiento requiere especificar cómo se llega a ella. El Teach Pendant distingue la planificación de camino geométrico y la parametrización temporal de dicho camino.

### 6.1. Movimiento PTP (Point-to-Point / MoveJ)

En un movimiento punto a punto se conecta la configuración inicial con la configuración articular de destino. La trayectoria se construye en el espacio de articulaciones. El TCP no está obligado a describir una línea recta en el espacio cartesiano.

### 6.2. Movimiento LIN (MoveL)

En el modo LIN, el segmento cartesiano se divide en puntos de referencia intermedios, incluyendo la interpolación de la inclinación. El método `Model.linear_path()` resuelve la inversa en cada punto usando la solución anterior como punto inicial.

El número de intervalos se calcula mediante:

$$
n=\max\left(1,\left\lceil\frac{\|\Delta\mathbf p\|}{5\ \mathrm{mm}}\right\rceil,
\left\lceil\frac{|\Delta\phi|}{2^\circ}\right\rceil\right)
$$

Si alguno de los objetivos no tiene solución o el cambio de una articulación entre puntos supera 20°, el programa rechaza la trayectoria lineal, evitando cambios bruscos de rama. El camino cartesiano es aproximado entre los puntos discretizados; no se garantiza una recta exacta bajo seguimiento físico.

![Comparación del recorrido del TCP en un movimiento PTP y en un movimiento LIN entre los mismos puntos](imagenes/comparacion_ptp_lin.png)

*Figura 9. Incorporar dos trayectorias obtenidas en simulación o un esquema basado en los recorridos calculados del robot.*

### 6.3. Interpolación PCHIP

La clase `Trajectory` emplea `PchipInterpolator` de SciPy para construir una curva cúbica por tramos que conecta los puntos articulares. La variable de camino se parametriza mediante la distancia articular máxima de cada intervalo. PCHIP ofrece continuidad en posición y primera derivada, preservando la forma de los datos y evitando oscilar innecesariamente entre puntos.

Para las secuencias de varias etapas, el programa interpola los puntos de cada tramo y se detiene en los límites de etapa, no en todos los puntos intermedios de LIN.

### 6.4. Ley de tiempo quíntica

Sobre la curva articular interpolada se aplica una ley quíntica de avance normalizado:

$$
s(\tau)=10\tau^3-15\tau^4+6\tau^5,\qquad \tau=\frac{t}{T}
$$

Con esta ley, $s(0)=0$, $s(1)=1$, y las derivadas primera y segunda de $s$ se anulan en ambos extremos. Esto suaviza los arranques y las llegadas sin alterar el camino geométrico previsto.

Como el máximo de $ds/d\tau$ es 1,875, se estima la duración de cada tramo como:

$$
T=\max\left(1{,}5\ \mathrm{s},\frac{1{,}875\,\max_{i,u}|dq_i/du|}{\dot q_{\max}}\right)
$$

En la versión publicada, $\dot q_{\max}=15^\circ/\mathrm{s}$. La frecuencia nominal de actualización es 20 Hz ($\Delta t=0,05$ s). Es una cota de velocidad de la **trayectoria de referencia**, no una medición de la velocidad física alcanzada por los actuadores. PCHIP no garantiza continuidad de aceleración en todos los puntos internos ni limita por sí mismo el jerk.

![Gráficas de las posiciones y velocidades articulares de una trayectoria, comparando el camino con la ley de avance quíntica](imagenes/interpolacion_trayectorias.png)

*Figura 10. Incorporar gráficas propias de posición y velocidad versus tiempo, con unidades, consignas y, si están disponibles, medidas físicas. No etiquetar una simulación como medición.*

Código asociado: `Model.linear_path()`, `quintic()` y clase `Trajectory` en [teach_pendant.py](teach_pendant/teach_pendant.py).

## 7. Control de los actuadores

### 7.1. Control de posición DYNAMIXEL

El nodo [control_servo.py](phantom_ws/src/pincher_control/pincher_control/control_servo.py) implementa el enlace entre ROS 2 y los motores reales mediante DYNAMIXEL SDK. La configuración utilizada por la interfaz corresponde a AX-12A, protocolo 1.0, bus a 1 Mbps y adaptador habitualmente conectado en `/dev/ttyUSB0`.

No se envían consignas de torque calculadas a partir de un modelo dinámico. El Teach Pendant publica **posiciones articulares deseadas en radianes**; el nodo adapta los valores a las unidades del registro de posición objetivo del actuador. El lazo interno del servomotor actúa para alcanzar la posición solicitada.

El perfil AX-12A de [dynamixel_profiles.py](phantom_ws/src/pincher_control/pincher_control/dynamixel_profiles.py) utiliza 0–1023 unidades, centro 512 y rango nominal de 300°. La conversión aplicada, considerando previamente el signo correspondiente a cada eje, puede expresarse como:

$$
p_{raw}=\mathrm{sat}_{[0,1023]}\left(\mathrm{round}\left[512+\frac{1023}{300^\circ}\,q_{deg}\right]\right)
$$

| Registro AX-12A utilizado | Dirección | Función |
|---|---:|---|
| Torque Enable | 24 | Habilita o deshabilita la actuación. |
| Goal Position | 30 | Consigna de posición. |
| Moving Speed | 32 | Parámetro de velocidad del servomotor. |
| Torque Limit | 34 | Límite de torque, cuando se configura explícitamente. |
| Present Position | 36 | Lectura de posición. |

El controlador establece de forma predeterminada `moving_speed=100` en unidades propias del AX-12A y lee las posiciones a 20 Hz nominales. Esto es diferente del límite de 15°/s usado por la planificación. El bus está configurado para cinco canales (IDs 1 a 5), mientras que la secuencia automática publica los cuatro ejes del brazo.

![Esquema del computador, adaptador DYNAMIXEL, bus de motores y retorno de posición, junto con el montaje físico](imagenes/control_dynamixel.png)

*Figura 11. Incorporar fotografía o esquema de la comunicación física y un ejemplo del intercambio de consignas y posiciones medidas.*

### 7.2. Realimentación y condiciones de supervisión

El controlador publica `/joint_states`, remapeado a `/pincher/joint_states_raw` en la ejecución completa. La clase `RobotInterface` convierte la medida a las coordenadas del modelo y distingue la consigna física de los estados visuales del gemelo.

El archivo [limites_phantom.json](teach_pendant/limites_phantom.json) contiene los rangos configurados para los ejes del montaje:

| Articulación | Mínimo | Máximo |
|---|---:|---:|
| Base | −150° | 150° |
| Hombro | −75° | 130° |
| Codo | −85° | 130° |
| Muñeca | −80° | 90° |

La configuración registrada tiene signos positivos, offsets de 0° y HOME de cuatro ceros. Son valores de software del montaje; no representan límites mecánicos o de colisión certificados.

| Condición de la interfaz | Comportamiento |
|---|---|
| Realimentación sin actualización durante 0,75 s | Detecta pérdida de conexión, detiene el envío de nuevas trayectorias y abandona el modo real. |
| Torque no confirmado o medida fuera de rango | Interrumpe la ejecución. |
| Error de seguimiento superior a 6° y no mayor que el máximo permitido | Congela el avance de la referencia para permitir recuperación; interrumpe si la condición persiste más de 3 s. |
| Error de seguimiento superior a 10° | Interrumpe la trayectoria. |
| Error final menor que 2° | Confirma llegada física; si no se confirma en el margen adicional, informa el fallo. |

Estos umbrales son parámetros de la versión publicada, no garantías de seguridad funcional. El paro de software deja de generar nuevas consignas, pero no equivale por sí solo a un paro de emergencia ni garantiza retención de una pieza.

Al iniciar el controlador real se deja el torque deshabilitado y no se ordena HOME automáticamente. La habilitación debe realizarse sólo con el robot en condición segura, sin obstrucciones y con posición, signos, límites y herramienta comprobados.

## 8. Visión artificial

El sistema de visión tiene como objetivo identificar, clasificar y localizar tres tipos de accesorios de PVC
de ½ pulgada: codos, tees y uniones.

La implementación utiliza técnicas de visión artificial clásica mediante Python, OpenCV y NumPy, integradas en la arquitectura de comunicación ROS 2. El reconocimiento se basa en el procesamiento digital de imágenes y la comparación geométrica de siluetas.

### 8.1. Arquitectura del sistema de visión

Para la adquisición de imágenes se empleó una cámara Logitech USB, ubicada sobre la superficie de trabajo del manipulador.

La comunicación entre la cámara y el sistema se realiza mediante el nodo `v4l2_camera_node`, encargado de adquirir y publicar imágenes en ROS 2.

| Parámetro | Configuración |
|---|---|
| Resolución | 640 × 480 píxeles |
| Formato de adquisición | YUYV |
| Altura de montaje | 655 mm |
| Interfaz física | USB |
| Tópico de imágenes | `/image_raw` |
| Tipo de mensaje | `sensor_msgs/msg/Image` |
| Biblioteca de procesamiento | OpenCV |

El nodo `pincher_vision` se suscribe al tópico de imágenes y utiliza CvBridge para convertir los mensajes de ROS 2 en matrices de NumPy compatibles con OpenCV, empleando la codificación BGR de 8 bits.

```mermaid
flowchart TD
    A["Cámara Logitech USB"] --> B["Linux / V4L2"]
    B --> C["v4l2_camera_node"]
    C -->|/image_raw| D["pincher_vision"]
    C -->|/image_raw| E["Teach Pendant"]
    D --> F["CvBridge"]
    F --> G["Matriz NumPy BGR"]
    G --> H["Procesamiento OpenCV"]
    H --> I["Clasificación y localización"]
    I -->|/pincher/vision/piezas| E
    E --> J["Planificación del movimiento"]
```

![Montaje físico de la cámara y superficie de recogida](imagenes/montaje_camara.jpg)

*Montaje cenital del sistema de visión y zona de trabajo del Pincher P1.*

### 8.2. Organización del código

Los archivos correspondientes al sistema de visión se encuentran en el directorio [`pincher_vision/`](pincher_vision/).

| Archivo | Función |
|---|---|
| [`vision.py`](pincher_vision/vision.py) | Adquisición, procesamiento, clasificación y localización de piezas. |
| [`plantillas.json`](pincher_vision/plantillas.json) | Almacenamiento de siluetas de referencia. |
| [`montaje_655.yaml`](pincher_vision/montaje_655.yaml) | Parámetros del montaje y calibración geométrica final. |
| [`config.yaml`](pincher_vision/config.yaml) | Configuración de los montajes preliminares. |
| [`receptor_vision.py`](pincher_vision/receptor_vision.py) | Recepción y comprobación de detecciones. |
| [`cinematica_inversa_vision.py`](pincher_vision/cinematica_inversa_vision.py) | Desarrollo de cinemática inversa analítica. |
| [`aproximar_union.py`](pincher_vision/aproximar_union.py) | Ensayos independientes de aproximación del manipulador. |

El archivo `vision.py` constituye el núcleo del sistema de percepción. Los archivos de cinemática y aproximación corresponden a desarrollos complementarios realizados durante la integración con el manipulador.

### 8.3. Procesamiento digital de imágenes

El algoritmo se divide en seis etapas principales:

```mermaid
flowchart TD
    A["1. Adquisición y conversión de formato"]
    B["2. Preprocesamiento y segmentación"]
    C["3. Extracción de contornos"]
    D["4. Normalización y reconocimiento"]
    E["5. Selección del punto de recogida"]
    F["6. Transformación de coordenadas"]
    G["Publicación de detecciones en ROS 2"]

    A --> B --> C --> D --> E --> F --> G

    H["plantillas.json"] --> D
    I["montaje_655.yaml"] --> B
    I --> F
```

#### Conversión a escala de grises

La imagen original posee tres canales de color, representados mediante una matriz de dimensiones 480 × 640 × 3.

Debido a que las piezas se identifican principalmente mediante su geometría, la imagen se convierte a escala de grises, reduciendo la información a una matriz bidimensional de intensidades.

$$
I=0.299R+0.587G+0.114B
$$

#### Segmentación por umbralización

Se realiza una segmentación binaria para separar las piezas claras del fondo oscuro.

$$
B(u,v)=
\begin{cases}
255, & I(u,v)>T \\
0, & I(u,v)\leq T
\end{cases}
$$

En el montaje final se configuró un umbral inicial de intensidad de 200, ajustable desde la interfaz de visión.

#### Procesamiento morfológico

Para reducir el ruido de la segmentación se aplica una apertura morfológica con un elemento estructurante de 3 × 3 píxeles.

Esta operación combina una erosión seguida de una dilatación:

$$
A\circ K=(A\ominus K)\oplus K
$$

La apertura permite eliminar pequeñas regiones aisladas y conservar aproximadamente la geometría de las piezas.

#### Extracción y filtrado de contornos

Se utiliza la función `cv2.findContours()` para identificar los contornos externos de las regiones segmentadas.

Los contornos se filtran mediante los siguientes criterios:

| Criterio | Valor |
|---|---|
| Área mínima | 300 px² |
| Área máxima | 35 % de la imagen |
| Contornos cortados por los bordes | Rechazados |
| Centro de la región de interés | (328, 342) px |
| Radio de la región de interés | 89 px |

La región de interés (ROI) delimita los puntos candidatos para la recogida, aunque no sustituye la validación cinemática del robot ni la comprobación de colisiones.

![Etapas del procesamiento digital de imágenes](imagenes/procesamiento_imagenes.png)

*Secuencia de procesamiento: imagen original, escala de grises,
segmentación binaria, apertura morfológica y extracción de contornos.*

### 8.4. Reconocimiento geométrico mediante plantillas

El reconocimiento se realiza comparando las siluetas detectadas con plantillas de referencia de las tres clases de accesorios.

Inicialmente, se captura una pieza representativa de cada clase.Su contorno se extrae, normaliza y almacena como una máscara binaria.

La normalización permite representar las siluetas en una matriz de 65 × 65 píxeles, con centro en (32,32) y radio de referencia de 29 píxeles.

Este procedimiento reduce la dependencia respecto a la posición y al tamaño aparente de la pieza en la imagen.

![Siluetas normalizadas de codo, tee y unión](imagenes/plantillas_vision.png)

#### Generación de rotaciones

Para reconocer accesorios colocados en diferentes orientaciones, se generan digitalmente variantes de cada plantilla mediante rotaciones de 5°.

La transformación de rotación bidimensional está dada por:

$$
R(\theta)=
\begin{bmatrix}
\cos\theta & -\sin\theta \\
\sin\theta & \cos\theta
\end{bmatrix}
$$

Las rotaciones se realizan alrededor del centro de la plantilla:

$$
p'=R(\theta)(p-p_c)+p_c
$$

| Parámetro | Valor |
|---|---|
| Incremento angular | 5° |
| Intervalo de rotación | 0° a 355° |
| Variantes por clase | 72 |
| Clases de accesorios | 3 |
| Total de variantes | 216 |

No es necesario capturar una imagen independiente para cada orientación, debido a que las rotaciones se generan internamente.

![Banco de rotaciones de una plantilla](imagenes/rotaciones_plantillas.png)

Las rotaciones permiten reconocer cambios de orientación dentro del plano de la imagen. No garantizan el reconocimiento de nuevas posturas tridimensionales o reflexiones de figuras asimétricas.

#### Métrica de similitud IoU

La clasificación se realiza mediante Intersection over Union (IoU), que mide el grado de superposición entre dos máscaras binarias.

$$
IoU(A,B)=\frac{|A\cap B|}{|A\cup B|}
$$

El algoritmo compara la silueta detectada con las variantes de cada clase y selecciona la mayor similitud obtenida.

Para aceptar una clasificación se deben cumplir dos condiciones:

$$
S_{\mathrm{mejor}}\geq 0.82
$$

$$
S_{\mathrm{mejor}}-S_{\mathrm{segunda}}\geq 0.055
$$

De esta manera se rechazan detecciones con baja similitud o clasificaciones ambiguas.

El resultado de IoU representa una similitud geométrica y no una probabilidad estadística de clasificación correcta.

![Comparación geométrica entre una detección y una plantilla](imagenes/comparacion_iou.png)

### 8.5. Selección del punto de recogida

La identificación de la clase no es suficiente para realizar una operación de manipulación. También se requiere determinar un punto adecuado para colocar la ventosa.

El centroide geométrico puede encontrarse cerca de un borde o fuera de la superficie útil de una pieza cóncava.

Por esta razón se utiliza la transformada de distancia:

$$
D(p)=\min_{b\in B}\|p-b\|
$$

Donde $p$ representa un píxel interior de la pieza y $B$ representa el conjunto de píxeles del fondo.

Se consideran candidatos los puntos cuya distancia al borde cumple:

$$
D(p)\geq 0.8D_{\max}
$$

Entre estos candidatos se selecciona un punto próximo al centroide. Adicionalmente, se establecieron criterios particulares para cada tipo de accesorio:

| Accesorio | Estrategia |
|---|---|
| Codo | Selección de un punto interior mediante transformada de distancia. |
| Unión acostada | Selección de un punto interior alejado de los bordes. |
| Tee | Identificación del ramal perpendicular para localizar el punto de recogida. |
| Unión de pie | Reconocimiento de la geometría anular y solicitud de reorientación. |

Las uniones de pie no generan una coordenada métrica válida de recogida. El sistema indica que requieren una reorientación previa.

El punto calculado representa una superficie candidata para la ventosa, pero no garantiza por sí solo un sellado neumático adecuado.

![Puntos de recogida calculados para los diferentes accesorios](imagenes/puntos_recogida.png)

### 8.6. Comunicación de las detecciones mediante ROS 2

El nodo de visión recibe las imágenes y publica las observaciones obtenidas mediante dos tópicos principales:

| Tópico | Tipo de mensaje | Operación |
|---|---|---|
| `/image_raw` | `sensor_msgs/msg/Image` | Suscripción |
| `/pincher/vision/piezas` | `std_msgs/msg/String` | Publicación |

Los resultados del procesamiento se estructuran mediante JSON.

Ejemplo:

```json
{
  "estado": "detecciones",
  "marco_xy": "baseFija_link",
  "piezas": [
    {
      "clase": "codo",
      "postura": "acostada",
      "similitud": 0.94,
      "uv_px": [350, 370],
      "xy_mm": [75.4, -15.2],
      "requiere_reorientacion": false
    }
  ]
}
```
El Teach Pendant recibe las detecciones, comprueba su validez y utiliza las coordenadas físicas como entrada para la planificación de movimientos.

El nodo de visión no controla directamente los actuadores, manteniendo una separación entre percepción, planificación y control.

![Detección de accesorios en la ventana de OpenCV](imagenes/detecciones_vision.png)

# 9. Calibración y localización

### 9.1. Calibración geométrica del montaje

Para convertir las posiciones de las piezas desde píxeles hasta coordenadas físicas se empleó una transformación proyectiva denominada homografía.

La calibración se realizó mediante un tablero cuadrado de dimensiones conocidas, ubicado respecto al sistema de referencia del manipulador.

Los parámetros correspondientes al montaje final se encuentran en [`montaje_655.yaml`](pincher_vision/montaje_655.yaml).

| Parámetro | Valor |
|---|---|
| Altura de la cámara | 655 mm |
| Resolución | 640 × 480 px |
| Lado del tablero | 99 mm |
| Borde de referencia X | 25 mm |
| Centro de la ROI | (328,342) px |
| Radio de la ROI | 89 px |

![Tablero utilizado para la calibración geométrica](imagenes/calibracion_tablero.png)

### 9.2. Cálculo de la homografía

La homografía relaciona las coordenadas de la imagen $(u,v)$ con las coordenadas métricas del plano de trabajo $(X,Y)$.

$$
\begin{bmatrix}
\tilde X\\
\tilde Y\\
w
\end{bmatrix}
=
\begin{bmatrix}
h_{11}&h_{12}&h_{13}\\
h_{21}&h_{22}&h_{23}\\
h_{31}&h_{32}&h_{33}
\end{bmatrix}
\begin{bmatrix}
u\\v\\1
\end{bmatrix}
$$

Las coordenadas cartesianas se obtienen mediante:

$$
X=\frac{\tilde X}{w}
\qquad
Y=\frac{\tilde Y}{w}
$$

La matriz posee nueve elementos, pero está definida salvo un factor de escala distinto de cero. Por tanto, presenta ocho parámetros independientes.

$$
GDL=9-1=8
$$

Cada correspondencia entre un punto de la imagen y su posición física aporta dos ecuaciones independientes, asociadas a las coordenadas X e Y.

Por esta razón, cuatro correspondencias en una configuración geométrica no degenerada permiten determinar la homografía.

Las correspondencias utilizadas fueron:

| Punto | u [px] | v [px] | X [mm] | Y [mm] |
|---|---:|---:|---:|---:|
| P1 | 269.35 | 306.14 | 124 | 49.5 |
| P2 | 393.54 | 306.36 | 124 | -49.5 |
| P3 | 393.78 | 431.39 | 25 | -49.5 |
| P4 | 269.09 | 432.10 | 25 | 49.5 |

La matriz se calcula mediante la función de OpenCV:

```python
H = cv2.getPerspectiveTransform(
    puntos_imagen,
    puntos_fisicos
)
```

![Correspondencias entre el plano de imagen y el plano físico](imagenes/homografia_calibracion.png)

### 9.3. Integración con el manipulador

Las coordenadas métricas obtenidas se publican con la referencia `baseFija_link` y se reciben desde el Teach Pendant.

La cámara convencional permite estimar la posición planar XY,pero no mide directamente la profundidad de las piezas.

La coordenada Z y la inclinación de la herramienta se configuran en la rutina de aproximación y recogida del manipulador.

```mermaid
flowchart LR
    A["Punto de recogida en píxeles"] --> B["Homografía"]
    B --> C["Coordenadas X, Y"]
    C --> D["Pose cartesiana objetivo"]
    E["Altura Z configurada"] --> D
    F["Inclinación de la ventosa"] --> D
    D --> G["Cinemática inversa"]
    G --> H["Planificación de trayectoria"]
```

La correspondencia entre la referencia de visión y la base del modelo utilizado por el Teach Pendant debe comprobarse
experimentalmente antes de ejecutar movimientos físicos.

### 9.4. Limitaciones y oportunidades de mejora

La implementación depende de la estabilidad del montaje, la iluminación y las condiciones geométricas de las piezas.

Se identificaron las siguientes oportunidades de mejora:

- Implementar una calibración intrínseca para corregir distorsiones ópticas de la cámara.
- Utilizar más correspondencias para estimar la homografía y puntos independientes para validar su precisión.
- Compensar los errores de perspectiva asociados a la altura de los accesorios.
- Mejorar la uniformidad de la iluminación y evaluar métodos de segmentación adaptativa.
- Delimitar el espacio de recogida considerando el alcance, las restricciones articulares y las posibles colisiones.
- Evaluar cuantitativamente los errores de clasificación y localización mediante ensayos independientes.
- Incorporar una matriz de confusión para las pruebas implementadas.

La documentación detallada sobre la configuración, calibración y ejecución independiente del detector se encuentra en la
[guía técnica del sistema de visión](pincher_vision/README.md).

## 10. Teach Pendant y gemelo digital

### 10.1. Interfaz de operación

La interfaz se desarrolló en Python con Tkinter y comunicación ROS 2 a través de `rclpy`. Su propósito es centralizar el control del manipulador de forma que el operador no deba introducir manualmente mensajes ROS para cada movimiento.

![Captura del Teach Pendant en modo de control manual mostrando los deslizantes articulares, posición cartesiana, HOME y estado de conexión](imagenes/teach_pendant_manual.png)

*Figura 16. Incorporar la captura real del modo manual. Identificar los controles articulares y cartesianos, el modo virtual/real y la función HOME.*

| Funcionalidad | Descripción |
|---|---|
| Control articular | Mando directo de base, hombro, codo y muñeca. |
| Control cartesiano | Introducción de X, Y, Z e inclinación del TCP, con planificación PTP o LIN. |
| HOME | Retorno a una configuración de referencia, previa validación del recorrido. |
| JOG & TEACH | Ajuste del robot y almacenamiento/recuperación de configuraciones articulares. |
| Visión | Visualización de imágenes y detecciones de los accesorios. |
| Operación automática | Captura de objetivo, parametrización de alturas, cálculo y simulación/ejecución. |
| Estado y diagnóstico | Información de conexión, torque, seguimiento y errores del movimiento. |

### 10.2. Organización interna del programa

| Bloque en `teach_pendant.py` | Responsabilidad |
|---|---|
| `HardwareConfig` | Conversión entre articulaciones del modelo y hardware; signos, offsets, límites y HOME. |
| `Model` | Lectura URDF, cinemática directa, pose, inversa numérica y trayectorias LIN. |
| `RobotInterface` | Tópicos articulares, realimentación y cliente de servicio de torque. |
| `Trajectory` | Interpolación PCHIP, duración de etapas y generación de posiciones de referencia. |
| `App` | Interfaz, eventos de usuario, visión, JOG & TEACH, planificación automática y supervisión. |
| Inicialización | Generación del Xacro, arranque del robot_state_publisher y de RViz. |

El método `tick()` procesa mensajes ROS sin bloquear el ciclo gráfico de Tkinter, actualiza la información medida, supervisa el movimiento y publica los estados para el modelo virtual.

### 10.3. Gemelo digital cinemático

Al iniciar el Teach Pendant se genera el URDF con ventosa y se ejecutan automáticamente `robot_state_publisher` y RViz 2. La interfaz publica estados articulares en `/joint_states`; el publicador del modelo calcula las transformaciones TF y RViz muestra la configuración resultante.

- **Modo virtual:** permite planificar y visualizar los movimientos sin enviar consignas al manipulador físico. La inversa no impone los límites físicos configurados.
- **Modo real:** se parte de la posición articular medida, se comprueba la conexión y se respetan los límites de hardware configurados antes de enviar posiciones. La visualización se actualiza a partir del estado real recibido.

![Captura de RViz mostrando la ventosa y una pose del robot junto con la misma configuración en el manipulador físico](imagenes/gemelo_digital_pincher.png)

*Figura 17. Incorporar comparación del gemelo y el robot físico en una misma pose, indicando si el estado procede de una consigna virtual o de la realimentación.*

La representación es un **gemelo cinemático**, no una simulación validada de la dinámica, el contacto, el vacío o el torque requerido. Tampoco hay una comprobación integral de colisiones mediante un planificador de obstáculos. Que un recorrido aparezca correctamente en RViz no demuestra que sea seguro ni realizable por el brazo bajo carga.

### 10.4. Enseñanza de poses

El operador puede situar el manipulador mediante JOG, copiar su estado articular y guardar la pose con un nombre. Las configuraciones guardadas se recuperan posteriormente para planificar una nueva trayectoria. Esto facilita repetir posiciones de referencia, como la transición y la entrega a la banda.

La interfaz genera `teach_pendant/poses_phantom.json` al guardar poses y `teach_pendant/offset_vision.json` al guardar compensaciones. Estos archivos no forman parte de esta versión publicada; deben recuperarse desde el equipo de pruebas si se quieren conservar las posiciones enseñadas del montaje.

![Captura de la función JOG & TEACH con poses de entrega guardadas o fotografía de las configuraciones enseñadas](imagenes/poses_ensenadas.png)

*Figura 18. Incorporar evidencias de las poses de referencia realmente usadas, con sus nombres o configuraciones articulares.*

## 11. Sistema de vacío

La herramienta de recogida se compone de un acople, una ventosa y una bomba de vacío. El objetivo es que la ventosa haga contacto con una zona adecuada de la superficie, mantenga la pieza durante la retirada y la libere al depositarla.

![Fotografía del montaje real de ventosa, acople, manguera y bomba conectada a su etapa de accionamiento](imagenes/montaje_vacio.jpg)

*Figura 19. Incorporar una fotografía propia del sistema neumático y eléctrico, identificando la herramienta, el driver y la Raspberry Pi.*

Durante el desarrollo se comprobó el encendido y apagado de la bomba mediante una salida digital de la Raspberry Pi. El control ON/OFF se probó por separado. La secuencia deseada es:

1. Activar el vacío al llegar al punto de recogida.
2. Mantener la succión durante la elevación y el traslado.
3. Desactivar el vacío únicamente cuando la pieza esté apoyada en la zona de entrega.
4. Verificar la liberación antes de la retirada de la herramienta.

Una solicitud de servicio ON/OFF con confirmación de respuesta es una interfaz adecuada para una acción discreta. Sin embargo, una confirmación de software del comando no garantiza la presencia de una pieza, el nivel de vacío o su liberación física.

**Estado de la integración:** el Teach Pendant publicado indica que el accionamiento de vacío está pendiente. No se encontró en esta rama el programa de GPIO de Raspberry Pi ni un cliente del servicio de vacío dentro del Teach Pendant. Por ello, se documenta la prueba aislada reportada por el equipo, sin presentar una conexión automática que el código publicado no contiene.

![Captura o secuencia fotográfica de la prueba aislada de la bomba activada y desactivada desde Raspberry Pi](imagenes/prueba_bomba_vacio.png)

*Figura 20. Incorporar evidencia de encendido/apagado y, si está disponible, del contacto y succión de una pieza. Añadir el enlace del video en la sección de resultados.*

La liberación mediante el simple apagado o inversión de giro de la bomba no se consideró suficientemente confiable. Una mejora planteada es añadir un venteo controlado de la ventosa mediante una válvula 3/2 y realimentación de vacío para confirmar agarre y liberación. Esta propuesta no se presenta como una modificación ya instalada.

## 12. Integración y secuencia automática

### 12.1. De la imagen a las referencias articulares

El proceso de operación automática aprovecha las detecciones de visión para construir un objetivo de recogida. El operador selecciona el tipo de pieza, captura sus coordenadas y define los parámetros de la trayectoria.

![Captura del Teach Pendant en operación automática mostrando la clase de accesorio, coordenadas, compensación XYZ, alturas, inclinación y botones de cálculo y ejecución](imagenes/teach_pendant_automatico.png)

*Figura 21. Incorporar la interfaz real de la rutina automática y los campos que parametrizan el recorrido.*

```mermaid
flowchart TD
    I["Seleccionar clase y capturar detección"] --> V{"Detección válida y reciente?"}
    V -->|No| E["Informar rechazo y volver a capturar"]
    V -->|Sí| P["Aplicar compensaciones XYZ y parámetros"]
    P --> K["Generar cuatro objetivos cartesianos"]
    K --> IK["Resolver IK y planificar etapas PTP/LIN"]
    IK --> S{"Plan válido?"}
    S -->|No| E2["Revisar ajustes, alcance o límites"]
    S -->|Sí| M["Visualizar plan virtual"]
    M --> R["Para ejecutar en real: recalcular desde la pose medida"]
    R --> C{"Torque, conexión, pose inicial y pieza válidos?"}
    C -->|No| E2
    C -->|Sí| X["Publicar posiciones y supervisar seguimiento"]
    X --> F{"Movimiento confirmado?"}
    F -->|No| A["Interrumpir y revisar el estado"]
    F -->|Sí| T["Poses enseñadas de transferencia · validación pendiente del ciclo integral"]
```

La función `get_auto_detection()` exige imagen y detecciones con antigüedad máxima de 2 s, clase seleccionada, pieza acostada, marco `baseFija_link`, XY finito y similitud de al menos 0,80. Si hay varias candidatas válidas de la misma clase, escoge la de mayor similitud. El umbral interno del clasificador de visión es 0,82.

### 12.2. Generación del recorrido de recogida

El método `make_auto_targets()` genera una secuencia de cuatro objetivos:

| Etapa | Movimiento | Objetivo |
|---|---|---|
| Aproximación | PTP | Ubicar la herramienta sobre la pieza. |
| Recogida | LIN | Descender verticalmente hasta el punto de contacto parametrizado. |
| Elevación | LIN | Elevar el TCP conservando XY y la inclinación de recogida. |
| Retirada | PTP | Alcanzar un radio y altura mayores, con la inclinación de retirada indicada. |

Las alturas deben satisfacer la condición $Z_{recogida}<Z_{aproximacion}\leq Z_{elevacion}<Z_{retirada}$. El radio de retirada debe ser mayor que la distancia radial de la pieza respecto al origen empleado por el programa.

![Diagrama sobre el montaje físico o captura de RViz que identifique aproximación, descenso de recogida, elevación y retirada](imagenes/secuencia_recogida.png)

*Figura 22. Incorporar las cuatro etapas con flechas y sus tipos PTP o LIN. La herramienta debe aparecer en las posiciones realmente planificadas.*

### 12.3. Ejecución y comprobaciones

| Función | Papel en la secuencia |
|---|---|
| `capture_auto_piece()` | Captura clase, XY y similitud de una observación válida. |
| `make_auto_targets()` | Convierte la detección y parámetros del operador en objetivos cartesianos. |
| `calculate_auto()` | Calcula configuraciones y camino articular completo para las etapas. |
| `simulate_auto()` | Reproduce el plan virtual sin mandar el hardware. |
| `execute_auto_real()` | Comprueba el plan real, inicia la trayectoria y supervisa su ejecución. |

Antes de iniciar un plan físico, la interfaz exige torque habilitado, controlador conectado, plan calculado expresamente en modo real, configuración sin modificaciones, una detección válida cuyo desplazamiento respecto a la capturada no supere 3 mm, y una pose medida que difiera como máximo 1° por articulación de la pose inicial planificada. Se comprueban los límites de las configuraciones y se supervisa el seguimiento durante el movimiento.

Estas comprobaciones son condiciones de software para evitar ciertas ejecuciones obsoletas. No confirman que el objetivo corresponda físicamente al centro de succión, que exista sellado ni que el volumen barrido esté despejado.

### 12.4. Traslado y entrega

Después de la recogida y retirada, se ensayó la enseñanza de configuraciones para girar y llevar la pieza a la zona próxima a la banda transportadora. El Teach Pendant permite recuperar esas poses y planificar el movimiento correspondiente.

![Secuencia fotográfica del manipulador girando hacia la banda, pose de entrega y posición final de la herramienta](imagenes/transferencia_banda.png)

*Figura 23. Incorporar únicamente etapas realmente ejecutadas. Señalar si alguna posición sólo fue enseñada o simulada.*

La secuencia automática incluida en el código termina en retirada: no contiene un ciclo único cerrado con depósito confirmado, apagado automático del vacío y recepción por otra estación. La incorporación de las poses de transferencia y la confirmación de entrega constituyen el siguiente paso hacia la integración completa.

## 13. Pruebas y resultados

### 13.1. Matriz de validación de P1

La tabla distingue las funciones presentes en el código, los ensayos reportados durante el desarrollo y las comprobaciones que todavía necesitan evidencia cuantitativa. Se debe evitar equiparar una función implementada con la validación experimental de un ciclo.

| Prueba | Resultado o estado | Evidencia en el README / código |
|---|---|---|
| Reconocimiento de codo, tee y unión | Ensayado con capturas de la cámara. | Figuras 12–14, `pincher_vision/README.md`. |
| Obtención de XY mediante homografía | Implementada y ajustada al montaje; falta caracterizar error en puntos independientes. | Figura 15, `montaje_655.yaml`. |
| Modelado URDF y marcos TF | Modelo con ventosa visualizado en RViz. | Figura 5 y grafo TF de `documentacion/TF`. |
| Cinemática inversa | Solucionador analítico de referencia y método numérico integrado. | Figuras 7–8, archivos respectivos. |
| Movimiento PTP y LIN | Implementado, ensayado en control y visualización. | Figura 9 y `teach_pendant.py`. |
| Interpolación y seguimiento | Trayectorias PCHIP/quínticas implementadas; faltan gráficas físicas cuantitativas de seguimiento. | Figura 10. |
| Mando y realimentación DYNAMIXEL | Comunicación y movimientos reales reportados. | Figura 11. |
| Teach Pendant y enseñanza | Control manual, cartesiano, visualización y almacenamiento de poses. | Figuras 16–18 y 21. |
| Accionamiento de vacío | ON/OFF probado aisladamente; integración automática por verificar. | Figuras 19–20. |
| Aproximación y recogida | Pruebas físicas reportadas en la sustentación. | Figura 22 y video de demostración por enlazar. |
| Traslado y depósito en banda | Poses enseñadas; ciclo integral y recepción no confirmados. | Figura 23. |
| Repetibilidad, tiempo de ciclo y tasa de éxito | Pendiente de ensayo sistemático. | Tabla de métricas de la sección 13.4. |

### 13.2. Ensayo de clasificación y cinemática

La [documentación del detector](pincher_vision/README.md#ensayos-y-solución-de-problemas) registra una sesión inicial de 46 capturas. Tres se utilizaron como plantillas y las otras 43 correspondían a piezas acostadas individuales, uniones de pie, escenas con varias clases y un fondo vacío. En esa sesión se reportó coincidencia de las clases y cantidades esperadas. El umbral se ajustó durante la misma sesión, por lo que no debe interpretarse como una evaluación independiente de exactitud ni como una garantía de desempeño bajo otras condiciones de iluminación o posición.

En la sustentación se reportó además el siguiente ejercicio de convergencia de la inversa numérica. Se evaluaron las 50 semillas de forma independiente para comparar el número de inicializaciones convergentes y las soluciones distintas; en el uso normal, la búsqueda admite terminación anticipada. La tabla no representa 50 movimientos físicos.

| Objetivo cartesiano (mm, inclinación) | Virtual: semillas convergentes → soluciones distintas | Real: semillas convergentes → soluciones distintas |
|---|---:|---:|
| (120, 0, 66), −90° | 50/50 → 4 | 29/50 → 1 |
| (160, 0, 170), −45° | 34/50 → 2 | 46/50 → 1 |
| (400, 0, 66), −90° | 0/50 → 0 | 0/50 → 0 |

El término «real» de este ensayo se refiere al modo de solución con restricciones articulares físicas configuradas, no a una prueba de esas 50 configuraciones sobre los servomotores. Los datos proceden de la presentación del equipo; el script y los registros originales de este ensayo no están incorporados en la rama. Se requiere conservarlos para reproducir cuantitativamente la comparación.

### 13.3. Limitación mecánica en extensión

Durante las pruebas físicas se observó que una postura calculada como alcanzable puede ser exigente para los servomotores, especialmente al extender el brazo y mantener la herramienta o transportar una pieza.

El momento gravitacional de una carga aislada respecto a un eje puede aproximarse con:

$$
\tau_{carga}=m g d_\perp
$$

donde $d_\perp$ es la distancia perpendicular de la línea de acción del peso al eje de giro. El torque total demanda además considerar pesos de eslabones y herramienta, postura, aceleración, rozamiento y pérdidas. Una extensión mayor puede aumentar la demanda sobre hombro y codo; la validez cinemática no garantiza capacidad dinámica.

![Secuencia real o diagrama de una postura extendida del manipulador que evidencie el brazo de palanca de la herramienta y la pieza](imagenes/limitacion_torque.png)

*Figura 24. Incorporar fotografía o esquema del caso observado y del brazo de palanca perpendicular. No incluir un valor de torque sin medición o cálculo sustentado.*

El AX-12A dispone de mecanismos de alarma y protección. La pérdida de fuerza observada es compatible con una posible condición de sobrecarga, pero no se dispone de un registro de diagnóstico que permita confirmar la causa específica. Debe verificarse antes de reanudar una prueba. No se propone eliminar límites o protecciones para alcanzar una postura.

### 13.4. Indicadores y evaluación cuantitativa pendiente

Los criterios del enunciado incluyen clasificación, éxito de recogida/colocación, transferencia, tiempo de ciclo, consistencia y comparación con una referencia manual. Para el subsistema P1 se proponen registrar al menos diez ciclos por condición o receta cuando los recursos y el tiempo de laboratorio lo permitan, junto con un protocolo seguro y la evidencia de cada intento.

| Indicador | Método de cálculo o registro | Resultado publicado |
|---|---|---|
| Exactitud de clasificación por clase y global | Piezas correctamente clasificadas / piezas evaluadas. | Pendiente de ensayo independiente. |
| Error de localización XY (mm) | $e_{xy}=\sqrt{(X_d-X_m)^2+(Y_d-Y_m)^2}$ en puntos de referencia medidos; media y máximo. | Pendiente de caracterización. |
| Error articular de seguimiento | Diferencia entre consigna y medida por eje; RMSE y error máximo, en grados. | Pendiente de registro/curvas. |
| Éxito de recogida | Intentos con recogida confirmada sin reintento / intentos totales. | Pendiente de registro. |
| Éxito de colocación y transferencia | Piezas depositadas y recibidas correctamente / intentos de transferencia. | Pendiente de ciclo integral. |
| Tiempo de ciclo manual y automatizado | Intervalo desde orden de inicio hasta finalización confirmada; registrar media, dispersión e intervenciones. | Pendiente de comparación. |
| Disponibilidad y fallas | Número de paradas, causa, recuperación y duración. | Pendiente de bitácora sistemática. |

La siguiente plantilla sirve para registrar resultados sin inventar valores:

| Ensayo | Pieza | X/Y referencia | X/Y visión | Error XY (mm) | Recogida | Entrega confirmada | Tiempo (s) | Observaciones |
|---|---|---|---|---:|---|---|---:|---|
| — | — | — | — | — | — | — | — | Completar con mediciones propias. |

### 13.5. Demostración y evidencias audiovisuales

![Fotografía del manipulador durante la prueba real con la ventosa y la pieza de PVC](imagenes/funcionamiento_pincher.jpg)

*Figura 25. Incorporar fotografía final de la prueba de funcionamiento en el laboratorio.*

| Evidencia en video | Qué debe demostrar | Enlace |
|---|---|---|
| Operación manual y gemelo digital | Control de articulaciones, movimiento cartesiano y correspondencia visual. | Pendiente de añadir enlace propio. |
| Sistema de visión | Reconocimiento de las tres clases y localización métrica. | Pendiente de añadir enlace propio. |
| Prueba ON/OFF de vacío | Accionamiento aislado de bomba y comportamiento de la ventosa. | Pendiente de añadir enlace propio. |
| Rutina de recogida | Aproximación, descenso, succión, elevación y retirada efectivamente observados. | Pendiente de añadir enlace propio. |
| Traslado y entrega | Identificar las etapas ensayadas y las que aún necesitan confirmación. | Pendiente de añadir enlace propio. |

Los videos deben enlazarse desde el README, por ejemplo a Google Drive con permisos de lectura para la entrega. Toda intervención manual o secuencia parcialmente ejecutada debe indicarse.

## 14. Oportunidades de mejora

| Área | Mejora propuesta y justificación |
|---|---|
| Calibración y visión | Calibrar intrínsecos y distorsión, verificar homografía con puntos independientes, compensar el efecto de la altura de la pieza y evaluar otras condiciones de iluminación. |
| Cinemática | Comparar analítica y numérica con las mismas referencias, límites, objetivos, tiempos de cálculo y errores. |
| Trayectorias | Medir posiciones, velocidades y errores; configurar límites explícitos de aceleración y jerk en función de los actuadores. |
| Espacio de trabajo | Mapear el alcance bajo carga, caracterizar zonas singulares, interferencias, colisiones y posturas exigentes. |
| Vacío | Integrar el accionamiento, incorporar venteo controlado con válvula 3/2 y medir el vacío para confirmar agarre y liberación. |
| Raspberry Pi y ROS 2 | Estabilizar la conexión, gestionar el arranque de procesos, documentar GPIO y verificar las comunicaciones distribuidas. |
| HMI de línea | Añadir estados de estaciones, recetas, contadores, alarmas, trazabilidad y permisos de transferencia. |
| Coordinación con ABB Caín | Definir zona de intercambio, autorización de entrada, exclusión mutua y confirmación de recepción. |
| Validación experimental | Registrar ensayos repetibles, comparar ejecución manual y automatizada, documentar fallos y calcular métricas. |

Estas mejoras no deben confundirse con funciones ya existentes. En particular, la priorización del agarre y la liberación confirmados, la separación de zonas y los límites físicos verificados es necesaria antes de considerar un ciclo completo.

## 15. Instalación, ejecución y operación

### 15.1. Preparación e instalación

#### Requisitos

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

#### Descargar el proyecto

Mientras la reorganización está en su rama de trabajo, clona esa versión:

```bash
cd ~
git clone -b reorganizacion-proyecto https://github.com/Snegunal/Proyecto-Robotica.git
cd ~/Proyecto-Robotica
```

Una vez integrada la reorganización en `main`, basta con clonar el repositorio sin la opción `-b reorganizacion-proyecto`. Si ya tienes el repositorio en otra carpeta (por ejemplo, `~/Proyecto-Robotica-Limpio`), conserva esa ruta y úsala en los comandos siguientes; no es necesario volver a clonarlo.

#### Compilar el workspace (primera instalación o cambios en los paquetes ROS)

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

### 15.2. Puesta en marcha del sistema completo

Conecta la cámara Logitech, el adaptador DYNAMIXEL y la alimentación del manipulador. Comprueba que la zona de movimiento esté despejada, que la estación corresponda a la configuración calibrada y que el paro del robot esté disponible.

Abre **cuatro terminales independientes** y mantenlas abiertas durante la ejecución. Todas utilizan `ROS_DOMAIN_ID=42` y `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, por lo que este procedimiento supone que los nodos se ejecutan en el mismo computador.

#### Terminal 1 — Teach Pendant y RViz

```bash
cd ~/Proyecto-Robotica
source /opt/ros/lyrical/setup.bash
source phantom_ws/install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

python3 teach_pendant/teach_pendant.py
```

Se abrirán la interfaz del Teach Pendant y RViz con el modelo del PhantomX Pincher y la ventosa. No inicies otros publicadores de `/joint_states` o `/robot_description`, ni otro Teach Pendant en paralelo.

#### Terminal 2 — Cámara Logitech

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

#### Terminal 3 — Detección de piezas

```bash
cd ~/Proyecto-Robotica/pincher_vision
source /opt/ros/lyrical/setup.bash

export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

python3 vision.py --tablero montaje_655.yaml
```

Se abrirá la ventana de visión. Coloca las piezas acostadas y separadas dentro de la zona de recogida. El detector identifica el tipo de tubería y publica sus coordenadas en milímetros en `/pincher/vision/piezas`. El Teach Pendant recibe la imagen y las detecciones.

El archivo `montaje_655.yaml` corresponde al montaje cenital utilizado durante el desarrollo. Si se cambia la posición de la cámara, su altura, orientación o la mesa, se debe volver a comprobar la calibración antes de ordenar movimientos físicos.

#### Terminal 4 — Controlador del robot físico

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

### 15.3. Comprobación y operación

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

### 15.4. Procedimiento de operación

1. Comprobar que la herramienta, el adaptador serie, la cámara y la zona de trabajo corresponden al montaje validado. Mantener despejado el recinto y disponer de los medios de parada del laboratorio.
2. Iniciar los procesos según las terminales descritas. Comprobar que no haya otros publicadores de consignas o estados del gemelo.
3. Probar primero el Teach Pendant en modo virtual, incluyendo las etapas PTP y LIN. Revisar visibilidad de piezas, coherencia del TCP y trayectorias, recordando que RViz no simula el contacto ni verifica todas las colisiones.
4. Sólo con la zona segura y autorización de operación, conectar el modo real, comprobar la realimentación y habilitar el torque. Realizar movimientos de prueba controlados y revisar las tolerancias.
5. Seleccionar una pieza acostada y separada, capturar XY y comprobar visualmente que el punto corresponda a una superficie de contacto. Configurar las alturas e inclinaciones para el montaje.
6. Calcular en virtual y revisar el movimiento. Para ejecutarlo físicamente, seleccionar modo real, recapturar si es necesario, calcular desde la pose medida y ejecutar el plan real. No repetir automáticamente un plan rechazado.
7. Si se realiza una prueba de vacío independiente, coordinarla con el operador responsable y verificar la sujeción y liberación antes de cualquier traslado. No asumir que la interfaz publicada acciona la bomba automáticamente.
8. Después de la retirada, utilizar poses enseñadas únicamente si su trayectoria y la autorización de la zona de intercambio han sido verificadas. No iniciar una operación de otro robot en el volumen compartido sin confirmación.

La estación no es un sistema colaborativo certificado. Al compartir espacio con ABB Caín u otros robots se requieren resguardos y procedimientos de exclusión mutua, paro de emergencia y autorización adecuados al laboratorio.

### 15.5. Cierre y recuperación segura

Detén las secuencias desde el Teach Pendant, deja el manipulador en una condición segura (considera que al deshabilitar el torque el brazo puede perder sustentación) y cierra los procesos. Puedes detener los nodos individualmente con `Ctrl+C`. Ante pérdida de comunicación, alarma, fallo de seguimiento o pérdida de sujeción, mantener el área despejada, aplicar el procedimiento seguro de parada del laboratorio y comprobar la causa antes de reiniciar. El cierre de un programa o paro por software no garantiza que el último objetivo del servomotor quede cancelado.

### 15.6. Ensayos independientes y diagnóstico

- [Diagnóstico de motores](phantom_ws/diagnostico/check_motors.py) y [lectura de posiciones](phantom_ws/diagnostico/read_positions.py).
- [Guía de visión y calibración](pincher_vision/README.md).
- [aproximar_union.py](pincher_vision/aproximar_union.py) corresponde a un ensayo independiente de cinemática geométrica y aproximación. No es necesario para las cuatro terminales del Teach Pendant. Su configuración histórica contempla dominio ROS 23 y referencias distintas; no debe ejecutarse simultáneamente con el sistema integrado. Validar primero en simulación.

Para examinar las comunicaciones del sistema integrado sin iniciar otro controlador:

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
ros2 topic list
ros2 service list
ros2 topic hz /pincher/joint_states_raw
```

## 16. Conclusiones

- La modularidad de ROS 2 permitió integrar la adquisición de imágenes, estimación de coordenadas, visualización, planificación y control del robot mediante interfaces separadas. La estación P1 constituye un aporte funcional a la fase de clasificación de la línea.
- La comparación de siluetas con visión clásica permite reconocer los tres accesorios y estimar un objetivo de recogida sin una red neuronal. Su confiabilidad depende de las condiciones de iluminación, la separación de las piezas y la calidad de la calibración; una homografía no resuelve por sí sola profundidad u orientación tridimensional.
- La modificación del efector terminal requirió redefinir el TCP. Se desarrolló una solución analítica de referencia y se consolidó un método numérico basado en el URDF en la interfaz. La experiencia muestra el valor de comparar métodos con criterios reproducibles antes de decidir cuál se mantiene.
- Las trayectorias PTP y LIN, la interpolación PCHIP y la ley quíntica permitieron organizar movimientos continuos y parametrizados. La comunicación de posición y la realimentación DYNAMIXEL permiten supervisar el seguimiento. No obstante, una trayectoria cinemáticamente válida puede exigir una capacidad física o un torque que el actuador no puede sostener.
- El Teach Pendant reúne controles que inicialmente se ejecutaban por separado, incluyendo enseñanza de poses, monitor de visión, planificación y RViz. La integración simplifica la operación, pero no sustituye las comprobaciones de seguridad, carga, colisiones o repetibilidad.
- Se reportaron pruebas de identificación, movimiento y recogida, y se ensayó el accionamiento ON/OFF de la bomba de forma aislada. La confirmación automática de agarre, la liberación, el depósito, la recepción por otra estación y la comparación cuantitativa de ciclos siguen siendo requisitos para demostrar el funcionamiento integral.

### Reflexión sobre el proceso de desarrollo

La inteligencia artificial fue una gran ayuda durante el desarrollo del proyecto. Sin embargo, encontramos que la velocidad con la que podemos generar e implementar código no siempre nos permite detenernos a analizar si estamos tomando las mejores decisiones. Por ejemplo, terminamos utilizando una cinemática inversa numérica cuando ya teníamos una solución analítica.

Nuestra responsabilidad como equipo no termina cuando el sistema funciona, sino cuando comprendemos y justificamos las decisiones que permiten su funcionamiento. Esto implica conocer los supuestos de cada modelo, conservar desarrollos previos y contrastar las soluciones con pruebas verificables.

## 17. Documentación, referencias y contribuciones

### 17.1. Documentos y código

- [Enunciado del proyecto final — Robótica Industrial 2026-II](documentacion/Proyecto_Final_Robotica_2026-II.pdf), Universidad Nacional de Colombia, LabSIR (especialmente secciones 2–5, 7–13).
- [Guía de visión, montaje y calibración](pincher_vision/README.md).
- [Descripción del robot](phantom_ws/src/phantomx_pincher_description/README.md).
- [Árbol TF registrado](documentacion/TF/frames_2026-12-13_11.50.13.pdf).
- [Registro de reorganización del código](documentacion/CAMBIOS.md).
- [Teach Pendant](teach_pendant/teach_pendant.py).
- [Controlador de servomotores](phantom_ws/src/pincher_control/pincher_control/control_servo.py).
- [Kit Phantom X Pincher ROS 2 — LabSIR](https://github.com/labsir-un/KIT_Phantom_X_Pincher_ROS2), repositorio de referencia de la estación.

`CONTEXTO_IA.md` conserva información histórica del desarrollo; para reproducir la configuración de entrega deben prevalecer el presente README y el código de esta rama.

### 17.2. Referencias técnicas

- ROBOTIS, documentación técnica del DYNAMIXEL AX-12A (e-Manual): https://emanual.robotis.com/docs/en/dxl/ax/ax-12a/
- ROS 2, documentación de conceptos y herramientas: https://docs.ros.org/en/lyrical/
- SciPy, documentación de optimización por mínimos cuadrados (`least_squares`) y `PchipInterpolator`: https://docs.scipy.org/doc/scipy/
- OpenCV, documentación de procesamiento de imágenes, contornos y transformaciones geométricas: https://docs.opencv.org/
- Spong, M. W., Hutchinson, S. y Vidyasagar, M. *Robot Modeling and Control*. Wiley, 2006.

### 17.3. Responsabilidades y bitácora

Los integrantes se identifican al inicio del documento. Los cambios de software y la reorganización pueden consultarse en el historial de commits y en `documentacion/CAMBIOS.md`. Para la entrega académica se requiere complementar la atribución individual con la información confirmada por el equipo (no asignar funciones sin verificar la autoría).

| Responsabilidad | Evidencia de contribución a completar por el equipo |
|---|---|
| Modelado, coordenadas y cinemática | Identificar responsable(s), desarrollo matemático, archivos y validaciones. |
| Control DYNAMIXEL y trayectorias | Identificar responsable(s), cambios de código y pruebas. |
| Visión y calibración | Identificar responsable(s), muestras, calibración y ensayos. |
| Teach Pendant e integración | Identificar responsable(s), interfaz, mensajes y secuencias. |
| Herramienta y vacío | Identificar responsable(s), diseño/montaje y pruebas de accionamiento. |
| Validación y documentación | Identificar responsable(s), evidencia, registros y participación en la demostración. |

**Nota de cierre documental:** las figuras apuntan a archivos en la carpeta `imagenes/` con nombres previstos para las capturas y fotografías propias. Subir esos recursos, agregar enlaces de video, completar contribuciones individuales y anexar registros cuantitativos cuando estén disponibles. El contenido distingue explícitamente los resultados reportados y las validaciones pendientes.
