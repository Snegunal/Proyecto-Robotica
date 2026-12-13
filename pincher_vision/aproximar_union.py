"""Calcula una sola aproximación para llevar manualmente al Pincher simulado."""
import argparse
import json
import math
from pathlib import Path
import shlex
import subprocess
import sys
import time
from tempfile import TemporaryDirectory

import xacro
import yaml

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker

ACTIVIDADES = Path(__file__).resolve().parents[1] / 'Inversa/phantom_ws/actividades'
sys.path.insert(0, str(ACTIVIDADES))
from cinematica_inversa import cinematica_directa, cinematica_inversa  # noqa: E402

ARTICULACIONES = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']


class Lectura(Node):
    def __init__(self):
        super().__init__('probar_aproximacion_union')
        self.estado = None
        self.detecciones = None
        self.create_subscription(JointState, '/joint_states', self.leer_estado, 10)
        self.create_subscription(String, '/pincher/vision/piezas', self.leer_vision, 1)

    def leer_estado(self, mensaje):
        posiciones = dict(zip(mensaje.name, mensaje.position))
        if all(nombre in posiciones for nombre in ARTICULACIONES):
            self.estado = [math.degrees(posiciones[nombre]) for nombre in ARTICULACIONES]

    def leer_vision(self, mensaje):
        self.detecciones = json.loads(mensaje.data)


def objetivo(detecciones, z_mesa, distancia):
    marco = detecciones['marco_xy']
    if marco != 'baseFija_link':
        raise ValueError(
            f'Marco recibido: {marco or "sin calibrar"}. '
            'Arranca solo una instancia de visión con --tablero montaje_655.yaml.'
        )
    estado = detecciones['estado']
    if estado == 'sin_imagen':
        raise ValueError('El nodo de visión no recibe imágenes de /image_raw')
    if estado != 'detecciones':
        raise ValueError(f'Visión: {estado}. Coloca la unión dentro del círculo y revisa el umbral.')
    candidatas = [p['xy_mm'] for p in detecciones['piezas']
                  if p['clase'] == 'union' and p['postura'] == 'acostada'
                  and p['requiere_reorientacion'] is False and p['xy_mm'] is not None]
    if len(candidatas) != 1:
        clases = ', '.join(p['clase'] for p in detecciones['piezas']) or 'ninguna'
        raise ValueError(
            f'Clases visibles: {clases}. Se necesita una sola unión acostada '
            'con coordenadas en milímetros.'
        )
    x, y = candidatas[0]
    return x, y, z_mesa + distancia



def soluciones_exactas(soluciones):
    return sorted(
        (s for s in soluciones if s['error_pos'] <= 1e-6 and s['error_phi'] <= 1e-6),
        key=lambda s: s['distancia'],
    )


def mostrar_geometria(soluciones):
    exactas = soluciones_exactas(soluciones)
    if not exactas:
        print('La geometría no alcanza esta posición con la inclinación solicitada.')
        return
    print('Soluciones geométricas, en grados [base, hombro, codo, muñeca, pinza]:')
    for solucion in exactas:
        angulos = ', '.join(f'{q:.2f}' for q in solucion['q'])
        detalle = '; '.join(solucion['errores']) or 'dentro de los límites'
        print(f'  [{angulos}] — {detalle}')


def interpolar(inicio, fin, t):
    return [a + (b - a) * t for a, b in zip(inicio, fin)]


def marcador_recorrido(inicio, solucion):
    marcador = Marker()
    marcador.header.frame_id = 'baseFija_link'
    marcador.ns = 'aproximacion_union'
    marcador.type = Marker.LINE_STRIP
    marcador.action = Marker.ADD
    marcador.pose.orientation.w = 1.0
    marcador.scale.x = 0.003
    marcador.color.a = 1.0
    marcador.color.r = 0.2 if solucion['valida'] else 1.0
    marcador.color.g = 0.8 if solucion['valida'] else 0.5
    for paso in range(61):
        t = paso / 60
        q = interpolar(inicio, solucion['q'], t)
        x, y, z, _ = cinematica_directa(q)
        marcador.points.append(Point(x=x / 1000, y=y / 1000, z=z / 1000))
    return marcador


def publicar_recorrido(nodo, inicio, solucion):
    prefijo = 'pincher_preview/'
    ruta = Path(__file__).resolve().parents[1] / (
        'phantom_ws/src/pincher_description/urdf/robot.xacro'
    )
    descripcion = xacro.process_file(str(ruta), mappings={'use_meshes': 'true'}).toxml()
    parametros = {'/**': {'ros__parameters': {
        'robot_description': descripcion, 'frame_prefix': prefijo,
    }}}
    with TemporaryDirectory(prefix='pincher_preview_') as carpeta:
        archivo = Path(carpeta) / 'preview.yaml'
        archivo.write_text(yaml.safe_dump(parametros))
        proceso = subprocess.Popen([
            'ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
            '--ros-args', '-r', '__ns:=/pincher_preview',
            '-p', 'publish_frequency:=30.0', '--params-file', str(archivo),
        ], start_new_session=True)
        try:
            animar_modelo(nodo, inicio, solucion, proceso)
        finally:
            if proceso.poll() is None:
                # ros2 run puede dejar el ejecutable hijo activo si solo se termina el wrapper.
                import os
                import signal
                try:
                    os.killpg(proceso.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
                proceso.wait()


def animar_modelo(nodo, inicio, solucion, proceso):
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    trazado = nodo.create_publisher(Marker, '/pincher/recorrido_preview', qos)
    articulaciones = nodo.create_publisher(JointState, '/pincher_preview/joint_states', 10)
    marcador = marcador_recorrido(inicio, solucion)
    marcador.header.frame_id = 'pincher_preview/baseFija_link'
    trazado.publish(marcador)
    inicio_animacion = time.monotonic()
    print('Modelo animado: /pincher_preview/robot_description. Ctrl+C para salir.')

    try:
        while rclpy.ok() and proceso.poll() is None:
            t = min(((time.monotonic() - inicio_animacion) % 5.0) / 4.0, 1.0)
            q = interpolar(inicio, solucion['q'], t)
            mensaje = JointState()
            mensaje.header.stamp = nodo.get_clock().now().to_msg()
            mensaje.name = ARTICULACIONES
            mensaje.position = list(map(math.radians, q))
            articulaciones.publish(mensaje)
            rclpy.spin_once(nodo, timeout_sec=0.0)
            time.sleep(0.05)
        if rclpy.ok():
            raise ValueError('El publicador del modelo URDF se cerró. Revisa su salida.')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_publisher(articulaciones)
        nodo.destroy_publisher(trazado)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--z-mesa-mm', type=float, default=6.0,
                        help='Cota medida de la cara superior del círculo verde en baseFija_link.')
    parser.add_argument('--aproximacion-mm', type=float, default=60.0)
    parser.add_argument('--phi-deg', type=float, default=180.0,
                        help='Inclinación de prueba del extremo del brazo, hacia abajo a 180 grados.')
    modos = parser.add_mutually_exclusive_group()
    modos.add_argument('--ver-recorrido', action='store_true',
                       help='Dibujar en RViz el recorrido geométrico, sin mover el brazo.')
    modos.add_argument('--diagnostico', action='store_true',
                        help='Mostrar soluciones geométricas aunque excedan límites, sin consigna.')
    args = parser.parse_args()
    valores = [args.z_mesa_mm, args.aproximacion_mm, args.phi_deg]
    if not all(math.isfinite(valor) for valor in valores) or args.aproximacion_mm <= 0:
        parser.error('Usa medidas finitas y una distancia de aproximación positiva')

    rclpy.init()
    nodo = Lectura()
    plazo = time.monotonic() + 5.0
    try:
        error_vision = 'No llegaron mensajes de /pincher/vision/piezas'
        while rclpy.ok() and time.monotonic() < plazo:
            rclpy.spin_once(nodo, timeout_sec=0.2)
            if nodo.detecciones is None:
                continue
            try:
                x, y, z = objetivo(nodo.detecciones, args.z_mesa_mm, args.aproximacion_mm)
            except ValueError as error:
                error_vision = str(error)
                continue
            if nodo.estado is not None:
                break
            error_vision = 'La visión tiene un objetivo válido, pero falta /joint_states'
        else:
            raise ValueError(error_vision)
        print(f'Objetivo tool en baseFija_link: X={x:.1f}, Y={y:.1f}, Z={z:.1f} mm, '
              f'phi={args.phi_deg:g} grados')
        soluciones, mejor = cinematica_inversa(x, y, z, args.phi_deg, nodo.estado)
        if args.ver_recorrido:
            candidatas = soluciones_exactas(soluciones)
            if not candidatas:
                raise ValueError('No hay recorrido geométrico para esta inclinación')
            elegida = mejor or candidatas[0]
            print('Ángulos finales [°]:', [round(q, 2) for q in elegida['q']])
            for error in elegida['errores']:
                print(error)
            publicar_recorrido(nodo, nodo.estado, elegida)
            return 0
        if args.diagnostico:
            mostrar_geometria(soluciones)
            return 0
        if mejor is None:
            alternativas = [phi for phi in range(-180, 181, 5)
                            if cinematica_inversa(x, y, z, phi, nodo.estado)[1] is not None]
            if alternativas:
                print(f'Otras inclinaciones con solución (grados, muestreo cada 5): {alternativas}')
            raise ValueError('No hay solución válida para esta pose con los límites actuales')
        carga = json.dumps(dict(name=ARTICULACIONES, position=list(map(math.radians, mejor['q']))))
        print('Consigna para simulación. Comprueba primero que use_hardware sea false.')
        print('ros2 topic pub --once /pincher/command sensor_msgs/msg/JointState '
              + shlex.quote(carga))
    except (OSError, ValueError, KeyError, TypeError, xacro.XacroException) as error:
        print(f'Prueba sin consigna: {error}', file=sys.stderr)
        return 1
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
