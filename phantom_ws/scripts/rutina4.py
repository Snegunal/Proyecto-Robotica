import math
import time

import rclpy
from sensor_msgs.msg import JointState

NOMBRES = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']

RUTINA_4 = [85, -20, 55, 25, 0]
HOME = [0, 0, 0, 0, 0]


ORDEN = [0, 1, 2, 3, 4]      
TOLERANCIA = 2.0             
TIEMPO_MAXIMO = 10.0         

rclpy.init()
nodo = rclpy.create_node('rutina4')
pub = nodo.create_publisher(JointState, '/pincher/command', 10)
posiciones = {}              


def leer_estado(msg):
    posiciones.update(zip(msg.name, msg.position))


nodo.create_subscription(JointState, '/joint_states', leer_estado, 10)

while pub.get_subscription_count() == 0:
    rclpy.spin_once(nodo, timeout_sec=0.1)

for i in ORDEN:
    nombre, grados = NOMBRES[i], RUTINA_4[i]

    msg = JointState()
    msg.name = [nombre]                   
    msg.position = [math.radians(grados)]
    pub.publish(msg)

    objetivo = math.radians(grados)
    t0 = time.time()
    rclpy.spin_once(nodo, timeout_sec=0.1)
    while time.time() - t0 < TIEMPO_MAXIMO:
        rclpy.spin_once(nodo, timeout_sec=0.05)
        if nombre in posiciones and abs(posiciones[nombre] - objetivo) <= math.radians(TOLERANCIA):
            break
    else:
        print(f'   aviso: {nombre} no llego a {grados} grados a tiempo')

for i in ORDEN:
    nombre, grados = NOMBRES[len(NOMBRES)-1-i], HOME[i]

    msg = JointState()
    msg.name = [nombre]                   
    msg.position = [math.radians(grados)]
    pub.publish(msg)

    objetivo = math.radians(grados)
    t0 = time.time()
    rclpy.spin_once(nodo, timeout_sec=0.1)
    while time.time() - t0 < TIEMPO_MAXIMO:
        rclpy.spin_once(nodo, timeout_sec=0.05)
        if nombre in posiciones and abs(posiciones[nombre] - objetivo) <= math.radians(TOLERANCIA):
            break
    else:
        print(f'   aviso: {nombre} no llego a {grados} grados a tiempo')

nodo.destroy_node()
rclpy.shutdown()