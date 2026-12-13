import math
import time

import rclpy
from sensor_msgs.msg import JointState

NOMBRES = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']

CONFIGURACIONES = [
    [0, 0, 0, 0, 0],
    [25, 25, 20, -20, 0],
    [0, 0, 0, 0, 0],
    [-35, 35, -30, 30, 0],
    [0, 0, 0, 0, 0],
    [85, -20, 55, 25, 0],
    [0, 0, 0, 0, 0],
    [80, -35, 55, -45, 0],
    [0, 0, 0, 0, 0]
]

PAUSA = 7.5
rclpy.init()
nodo = rclpy.create_node('secuencia')
pub = nodo.create_publisher(JointState, '/pincher/command', 10)

# Espera a que el controlador este escuchando
while pub.get_subscription_count() == 0:
    rclpy.spin_once(nodo, timeout_sec=0.1)

for cfg in CONFIGURACIONES:
    msg = JointState()
    msg.name = NOMBRES
    msg.position = [math.radians(g) for g in cfg]   
    pub.publish(msg)
    print('Enviado:', cfg)
    time.sleep(PAUSA)

nodo.destroy_node()
rclpy.shutdown()