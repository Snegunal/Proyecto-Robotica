    #!/usr/bin/env python3
"""Actividad 4: pruebas individuales supervisadas del PhantomX Pincher."""
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

ARTICULACIONES = {
    '1': ('Base', 'waist'),
    '2': ('Hombro', 'shoulder'),
    '3': ('Codo', 'elbow'),
    '4': ('Muñeca', 'wrist'),
    '5': ('Pinza', 'gripper'),
}
PASO_MAX = 5.0  # grados; tamaño máximo de cada paso, no del objetivo total
TOL = 0.6       # grados; aproximadamente dos cuentas AX-12A
TIMEOUT = 8.0   # segundos


class MovimientoIndividual(Node):
    def __init__(self):
        super().__init__('movimiento_individual')
        self.declare_parameter('state_topic', '/pincher/joint_states_raw')
        topic = self.get_parameter('state_topic').value
        self.pub = self.create_publisher(JointState, '/pincher/command', 10)
        self.sub = self.create_subscription(JointState, topic, self.estado, 1)
        self.posiciones = None

    def estado(self, msg):
        self.posiciones = dict(zip(msg.name, msg.position))
    def leer(self, joint):
        self.posiciones = None
        fin = time.monotonic() + 2.0
        while rclpy.ok() and time.monotonic() < fin:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.posiciones is not None and joint in self.posiciones:
                q = math.degrees(self.posiciones[joint])
                if math.isfinite(q):
                    return q
        raise RuntimeError(f'No se recibe estado válido de {joint}')

    def mover(self, joint, objetivo, inferior, superior):
        if not math.isfinite(objetivo) or not inferior <= objetivo <= superior:
            raise RuntimeError('Objetivo fuera del intervalo autorizado.')
        actual = self.leer(joint)
        print(f'Actual: {actual:.2f}° | Objetivo: {objetivo:.2f}°')
        if input('¿Recorrido completo libre y autorizado? Escribe SI: ').strip() != 'SI':
            raise RuntimeError('Movimiento cancelado por el operador.')
        actual = self.leer(joint)
        if not inferior <= actual <= superior:
            raise RuntimeError('Posición actual fuera del intervalo autorizado.')

        # El objetivo puede estar a cualquier distancia dentro del rango.
        # Avanzamos en pasos pequeños y verificamos cada posición intermedia.
        max_pasos = math.ceil(abs(objetivo - actual) / (PASO_MAX - TOL)) + 2
        for _ in range(max_pasos):
            diferencia = objetivo - actual
            if abs(diferencia) <= TOL:
                print(f'Objetivo: {objetivo:.2f}° | Medida: {actual:.2f}° | '
                      f'Error: {diferencia:+.2f}°')
                return

            paso = math.copysign(min(abs(diferencia), PASO_MAX), diferencia)
            intermedio = min(superior, max(inferior, actual + paso))
            if self.pub.get_subscription_count() != 1:
                raise RuntimeError('Se requiere un único suscriptor al tópico de órdenes.')

            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = [joint]
            msg.position = [math.radians(intermedio)]
            self.pub.publish(msg)

            fin = time.monotonic() + TIMEOUT
            consecutivas = 0
            while rclpy.ok() and time.monotonic() < fin:
                medida = self.leer(joint)
                if not inferior <= medida <= superior:
                    raise RuntimeError('Posición reportada fuera del intervalo autorizado.')
                consecutivas = consecutivas + 1 if abs(intermedio - medida) <= TOL else 0
                if consecutivas >= 3:
                    actual = medida
                    print(f'Paso confirmado: {actual:.2f}°')
                    break
            else:
                raise RuntimeError('Objetivo intermedio no confirmado dentro del tiempo permitido.')

        if abs(objetivo - actual) <= TOL:
            print(f'Objetivo: {objetivo:.2f}° | Medida: {actual:.2f}° | '
                  f'Error: {objetivo - actual:+.2f}°')
            return
        raise RuntimeError('No se alcanzó el objetivo dentro del número previsto de pasos.')

    def prueba(self):
        for tecla, (nombre, _) in ARTICULACIONES.items():
            print(f'{tecla}. {nombre}')
        opcion = input('Selecciona una articulación (1-5): ').strip()
        if opcion not in ARTICULACIONES:
            raise ValueError('Selección inválida.')
        nombre, joint = ARTICULACIONES[opcion]
        referencia = self.leer(joint)
        print(f'{nombre}: referencia medida = {referencia:.2f}°')
        inferior = float(input('Límite inferior autorizado (°): '))
        superior = float(input('Límite superior autorizado (°): '))
        if not (math.isfinite(inferior) and math.isfinite(superior)
                and inferior < superior and inferior <= referencia <= superior):
            raise ValueError('Intervalo inválido o referencia fuera de él.')
        objetivos = []
        for i in range(3):
            q = float(input(f'Posición absoluta {i+1} (°): '))
            if not math.isfinite(q) or not inferior <= q <= superior:
                raise ValueError('Objetivo fuera del intervalo autorizado o no válido.')
            objetivos.append(q)
        for i, objetivo in enumerate(objetivos, 1):
            print(f'\nPrueba {i}/3')
            self.mover(joint, objetivo, inferior, superior)
            print('Regreso a la referencia medida:')
            self.mover(joint, referencia, inferior, superior)
        print(f'Pruebas de {nombre} terminadas.')


def main(args=None):
    rclpy.init(args=args)
    node = MovimientoIndividual()
    try:
        node.prueba()
    except (KeyboardInterrupt, EOFError, ValueError, RuntimeError) as error:
        print(f'Prueba interrumpida: {error}')
        print('No se enviarán más órdenes. Verifica el robot; si es necesario, '
              'usa el procedimiento de parada del laboratorio.')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

