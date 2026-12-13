import math
import sys

# Parametros Denavit-Hartenberg (mm y grados): d, a, alpha, offset de theta
DH = [
    (129.77,    0.0, -90.0,   0.0),
    (0.0,  -104.74,   0.0,  90.0),
    (0.0,  -104.50,   0.0,   0.0),
    (0.0,     0.0,   90.0, -90.0),
]
TOOL_Z = 73.54   # mm: herramienta sobre el eje z del ultimo eslabon

ACTIVIDAD_7 = [
    [0, 0, 0, 0],
    [25, 25, 20, -20],
    [-35, 35, -30, 30],
    [85, -20, 55, 25],
    [80, -35, 55, -45],
]


def matriz_dh(theta, d, a, alpha):
    th, al = math.radians(theta), math.radians(alpha)
    ct, st, ca, sa = math.cos(th), math.sin(th), math.cos(al), math.sin(al)
    return [[ct, -st * ca,  st * sa, a * ct],
            [st,  ct * ca, -ct * sa, a * st],
            [0.0,      sa,       ca,      d],
            [0.0,     0.0,      0.0,    1.0]]


def mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def cinematica_directa(q):
    """q = [q1, q2, q3, q4] en grados -> (x, y, z en mm; roll, pitch, yaw en grados)."""
    T = [[float(i == j) for j in range(4)] for i in range(4)]
    for qi, (d, a, alpha, offset) in zip(q, DH):
        T = mul(T, matriz_dh(qi + offset, d, a, alpha))
    herramienta = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, TOOL_Z], [0, 0, 0, 1]]
    T = mul(T, herramienta)

    # Angulos RPY (convencion de ROS: R = Rz(yaw) * Ry(pitch) * Rx(roll))
    pitch = math.atan2(-T[2][0], math.hypot(T[2][1], T[2][2]))
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(T[2][1], T[2][2])
        yaw = math.atan2(T[1][0], T[0][0])
    else:                                    # singularidad (pitch = +-90 grados)
        roll = 0.0
        yaw = math.atan2(-T[0][1], T[1][1])
    return (T[0][3], T[1][3], T[2][3],
            math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def mostrar(q, r):
    print(f'q = {q} grados')
    print(f'   x = {r[0]:8.2f} mm   y = {r[1]:8.2f} mm   z = {r[2]:8.2f} mm')
    print(f'   roll = {r[3]:7.2f}   pitch = {r[4]:7.2f}   yaw = {r[5]:7.2f}  (grados)')


# --- Opcional: con --mover tambien mueve el robot (RViz) a esa posicion ---
publicar = None
if '--mover' in sys.argv:
    import rclpy
    from sensor_msgs.msg import JointState
    rclpy.init()
    nodo = rclpy.create_node('cinematica_directa')
    pub = nodo.create_publisher(JointState, '/pincher/command', 10)
    while pub.get_subscription_count() == 0:
        rclpy.spin_once(nodo, timeout_sec=0.1)

    def publicar(q):
        msg = JointState()
        msg.name = ['waist', 'shoulder', 'elbow', 'wrist']
        msg.position = [math.radians(v) for v in q]
        pub.publish(msg)

print('Ingresa q1 q2 q3 q4 en grados (ej: 25 25 20 -20).')
print("Escribe 'a7' para las 5 configuraciones de la Actividad 7, o Enter para salir.")
while True:
    texto = input('> ').strip().replace(',', ' ')
    if not texto:
        break
    if texto.lower() == 'a7':
        for q in ACTIVIDAD_7:
            mostrar(q, cinematica_directa(q))
        continue
    try:
        q = [float(v) for v in texto.split()]
        if len(q) != 4:
            raise ValueError
    except ValueError:
        print('Escribe exactamente 4 numeros.')
        continue
    mostrar(q, cinematica_directa(q))
    if publicar:
        publicar(q)

if publicar:
    nodo.destroy_node()
    rclpy.shutdown()