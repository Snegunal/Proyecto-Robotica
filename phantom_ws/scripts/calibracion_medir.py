import csv
import math
import sys
import time
from pathlib import Path

import rclpy
from sensor_msgs.msg import JointState

NOMBRES = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']


PRUEBAS = {
    'waist':    [-60, -30, 0, 30, 60],
    'shoulder': [-40, -20, 0, 20, 40],
    'elbow':    [-60, -30, 0, 30, 60],
    'wrist':    [-60, -30, 0, 30, 60],
    'gripper':  [-40, -20, 0, 20, 40],
}

MUESTRAS = 10          # lecturas que se promedian en cada posicion
TIEMPO_MAXIMO = 10.0   # segundos maximos esperando a que se estabilice
ARCHIVO = Path(__file__).parent / (sys.argv[1] if len(sys.argv) > 1 else 'calibracion.csv')

rclpy.init()
nodo = rclpy.create_node('calibracion')
pub = nodo.create_publisher(JointState, '/pincher/command', 10)
pos = {}          # ultima posicion leida (radianes)
buffer = []       # lecturas que se estan recolectando


def leer(msg):
    pos.update(zip(msg.name, msg.position))
    buffer.append(dict(zip(msg.name, msg.position)))


nodo.create_subscription(JointState, '/joint_states', leer, 10)
while pub.get_subscription_count() == 0:
    rclpy.spin_once(nodo, timeout_sec=0.1)
while not pos:
    rclpy.spin_once(nodo, timeout_sec=0.1)


def enviar(nombres, grados):
    msg = JointState()
    msg.name = list(nombres)
    msg.position = [math.radians(g) for g in grados]
    pub.publish(msg)


def esperar_estable(nombre):
    t0 = time.time()
    ref, t_ref = None, t0
    while time.time() - t0 < TIEMPO_MAXIMO:
        rclpy.spin_once(nodo, timeout_sec=0.05)
        p = pos.get(nombre)
        if p is None:
            continue
        if ref is None or abs(p - ref) > math.radians(0.15):
            ref, t_ref = p, time.time()
        elif time.time() - t_ref >= 0.6 and time.time() - t0 >= 0.8:
            return


def medir(nombre):
    buffer.clear()
    while len(buffer) < MUESTRAS:
        rclpy.spin_once(nodo, timeout_sec=0.1)
    valores = [b[nombre] for b in buffer[:MUESTRAS]]
    return math.degrees(sum(valores) / len(valores))


filas = []
try:
    for nombre in NOMBRES:
        enviar(NOMBRES, [0] * 5)               # todo a cero antes de probar una articulacion
        esperar_estable(nombre)
        for deseado in PRUEBAS[nombre]:
            enviar([nombre], [deseado])
            esperar_estable(nombre)
            medido = medir(nombre)
            error = deseado - medido
            filas.append([nombre, deseado, round(medido, 3), round(error, 3)])
            print(f'{nombre:9s} deseado={deseado:6.1f}  medido={medido:8.3f}  error={error:7.3f}')
    enviar(NOMBRES, [0] * 5)
    esperar_estable('waist')
except KeyboardInterrupt:
    print('Cancelado: se guardan las mediciones hechas hasta ahora.')

with open(ARCHIVO, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['articulacion', 'deseado_deg', 'medido_deg', 'error_deg'])
    w.writerows(filas)
print('Guardado en', ARCHIVO)

nodo.destroy_node()
rclpy.shutdown()