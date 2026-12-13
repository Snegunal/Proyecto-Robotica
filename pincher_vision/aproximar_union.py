"""Calcula y previsualiza la aproximación de la ventosa a una unión, tee o codo."""
import argparse
import json
from contextlib import ExitStack, contextmanager
from itertools import product
import math
import os
from pathlib import Path
import shlex
import select
import signal
import subprocess
import sys
import time
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

import xacro
import yaml

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt32
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from visualization_msgs.msg import Marker

ACTIVIDADES = Path(__file__).resolve().parents[1] / 'Inversa/phantom_ws/actividades'
sys.path.insert(0, str(ACTIVIDADES))
from cinematica_inversa import cinematica_directa, cinematica_inversa  # noqa: E402

ARTICULACIONES = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']
PREFIJO_VISTA = 'pincher_preview/'
VELOCIDAD_PRUEBA = 20
DESCENSO_MM = 15.0
SUBIDA_MM = 150.0
PASO_MAXIMO_DEG = 5.0
TOLERANCIA_DEG = 2.0
TOLERANCIA_SUBIDA_INTERMEDIA_DEG = 3.0


class Lectura(Node):
    def __init__(self):
        super().__init__('probar_aproximacion_union')
        self.estado = None
        self.detecciones = None
        self.ultimo_estado = 0.0
        self.ultima_deteccion = 0.0
        self.create_subscription(JointState, '/joint_states', self.leer_estado, 10)
        self.create_subscription(String, '/pincher/vision/piezas', self.leer_vision, 1)

    def leer_estado(self, mensaje):
        posiciones = dict(zip(mensaje.name, mensaje.position))
        if all(nombre in posiciones for nombre in ARTICULACIONES):
            self.estado = [math.degrees(posiciones[nombre]) for nombre in ARTICULACIONES]
            self.ultimo_estado = time.monotonic()

    def leer_vision(self, mensaje):
        self.detecciones = json.loads(mensaje.data)
        self.ultima_deteccion = time.monotonic()


def objetivo(detecciones, z_mesa, distancia, pieza_objetivo="union"):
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
        raise ValueError(f'Visión: {estado}. Coloca la pieza dentro del círculo y revisa el umbral.')
    candidatas = [p['xy_mm'] for p in detecciones['piezas']
                  if p['clase'] == pieza_objetivo and p['postura'] == 'acostada'
                  and p['requiere_reorientacion'] is False and p['xy_mm'] is not None]
    if len(candidatas) != 1:
        clases = ', '.join(p['clase'] for p in detecciones['piezas']) or 'ninguna'
        raise ValueError(
            f'Clases visibles: {clases}. Se necesita una sola pieza {pieza_objetivo} acostada '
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
        x, y, z, _ = cinematica_directa(q, ventosa=True)
        marcador.points.append(Point(x=x / 1000, y=y / 1000, z=z / 1000))
    return marcador


def configurar_rviz(archivo, fuente, urdf):
    configuracion = yaml.safe_load(fuente.read_text())
    gestor = configuracion['Visualization Manager']
    gestor['Global Options']['Fixed Frame'] = 'world'
    for panel in gestor['Displays']:
        if panel['Class'] == 'rviz_default_plugins/RobotModel':
            panel['Name'] = 'Pincher animado'
            panel['Description Source'] = 'File'
            panel['Description File'] = str(urdf)
            panel.pop('Description Topic', None)
            panel['TF Prefix'] = ''
    archivo.write_text(yaml.safe_dump(configuracion, sort_keys=False))


def cerrar_proceso(proceso):
    if proceso.poll() is not None:
        return
    try:
        os.killpg(proceso.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        proceso.wait(timeout=4)
    except subprocess.TimeoutExpired:
        os.killpg(proceso.pid, signal.SIGTERM)
        proceso.wait(timeout=4)


def descripcion_vista_previa(descripcion_dir):
    ruta = descripcion_dir / 'urdf/robot.xacro'
    robot = ElementTree.fromstring(xacro.process_file(
        str(ruta), mappings={'use_meshes': 'true', 'use_suction_cup': 'true'},
    ).toxml())
    for eslabon in robot.findall('link'):
        eslabon.set('name', PREFIJO_VISTA + eslabon.attrib['name'])
    for articulacion in robot.findall('joint'):
        for etiqueta in ('parent', 'child'):
            referencia = articulacion.find(etiqueta)
            referencia.set('link', PREFIJO_VISTA + referencia.attrib['link'])
    for malla in robot.iter('mesh'):
        archivo = malla.attrib['filename']
        prefijo = 'package://pincher_description/meshes/'
        if archivo.startswith(prefijo):
            malla.set('filename', (descripcion_dir / 'meshes' / archivo.removeprefix(prefijo)).as_uri())
    return ElementTree.tostring(robot, encoding='unicode')


@contextmanager
def abrir_visualizador():
    descripcion_dir = Path(__file__).resolve().parents[1] / 'phantom_ws/src/pincher_description'
    descripcion = descripcion_vista_previa(descripcion_dir)
    parametros = {'/**': {'ros__parameters': {'robot_description': descripcion}}}
    with TemporaryDirectory(prefix='pincher_preview_') as carpeta:
        archivo = Path(carpeta) / 'preview.yaml'
        vista = Path(carpeta) / 'pincher_preview.rviz'
        urdf = Path(carpeta) / 'pincher_preview.urdf'
        urdf.write_text(descripcion)
        archivo.write_text(yaml.safe_dump(parametros))
        configurar_rviz(vista, descripcion_dir / 'rviz/pincher.rviz', urdf)
        modelo = subprocess.Popen([
            'ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
            '--ros-args', '-r', '__ns:=/pincher_preview',
            '-r', 'joint_states:=/pincher_preview/joint_states',
            '-p', 'publish_frequency:=30.0', '--params-file', str(archivo),
        ], start_new_session=True)
        try:
            rviz = subprocess.Popen(['rviz2', '-d', str(vista)], start_new_session=True)
            try:
                yield modelo, rviz
            finally:
                cerrar_proceso(rviz)
        finally:
            cerrar_proceso(modelo)


def publicar_recorrido(nodo, inicio, solucion, *, repetir=True):
    with abrir_visualizador() as (modelo, rviz):
        animar_modelo(nodo, inicio, solucion, modelo, rviz, repetir)


def esperar_enter_en_vista(nodo, modelo, rviz, *, desde_cero=False):
    emisor = StaticTransformBroadcaster(nodo)
    alinear_marco_vista_previa(nodo, emisor)
    pub = nodo.create_publisher(JointState, '/pincher_preview/joint_states', 10)
    try:
        print('Cuando veas el Pincher en RViz, pulsa Enter en esta terminal.', flush=True)
        while rclpy.ok() and modelo.poll() is None and rviz.poll() is None:
            rclpy.spin_once(nodo, timeout_sec=0.05)
            postura = [0.0] * len(ARTICULACIONES) if desde_cero else nodo.estado
            if postura is not None:
                mensaje = JointState(name=ARTICULACIONES, position=list(map(math.radians, postura)))
                mensaje.header.stamp = nodo.get_clock().now().to_msg()
                pub.publish(mensaje)
            if select.select([sys.stdin], [], [], 0)[0]:
                if sys.stdin.readline() == '':
                    return False
                nodo.estado = nodo.detecciones = None
                return True
        return False
    finally:
        nodo.destroy_publisher(pub)



def alinear_marco_vista_previa(nodo, emisor):
    # El URDF de la vista previa usa el mismo mundo que el URDF del simulador.
    marco = TransformStamped()
    marco.header.stamp = nodo.get_clock().now().to_msg()
    marco.header.frame_id = 'world'
    marco.child_frame_id = PREFIJO_VISTA + 'world'
    marco.transform.rotation.w = 1.0
    emisor.sendTransform(marco)


def animar_modelo(nodo, inicio, solucion, modelo, rviz, repetir):
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    trazado = nodo.create_publisher(Marker, '/pincher/recorrido_preview', qos)
    articulaciones = nodo.create_publisher(JointState, '/pincher_preview/joint_states', 10)
    marcador = marcador_recorrido(inicio, solucion)
    marcador.header.frame_id = PREFIJO_VISTA + 'baseFija_link'
    emisor_tf = StaticTransformBroadcaster(nodo)
    alinear_marco_vista_previa(nodo, emisor_tf)
    trazado.publish(marcador)
    inicio_animacion = time.monotonic() + (0.0 if repetir else 2.0)
    print('Abriendo RViz para el modelo animado. Ctrl+C para salir.', flush=True)

    try:
        while rclpy.ok() and modelo.poll() is None and rviz.poll() is None:
            transcurrido = max(time.monotonic() - inicio_animacion, 0.0)
            if repetir:
                transcurrido %= 5.0
            t = min(transcurrido / 4.0, 1.0)
            q = interpolar(inicio, solucion['q'], t)
            mensaje = JointState()
            mensaje.header.stamp = nodo.get_clock().now().to_msg()
            mensaje.name = ARTICULACIONES
            mensaje.position = list(map(math.radians, q))
            articulaciones.publish(mensaje)
            rclpy.spin_once(nodo, timeout_sec=0.0)
            time.sleep(0.05)
        if rclpy.ok() and modelo.poll() is not None:
            raise ValueError('El publicador del modelo URDF se cerró. Revisa su salida.')
        if rclpy.ok() and rviz.returncode not in (None, 0):
            raise ValueError('RViz se cerró con un error. Revisa su salida.')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_publisher(articulaciones)
        nodo.destroy_publisher(trazado)


def trayectoria_real(inicio, solucion, z_objetivo):
    if not solucion['valida']:
        raise ValueError('La pose final excede los límites articulares')
    fin = solucion['q']
    salto = max(abs(a - b) for a, b in zip(inicio[:4], fin[:4]))
    cantidad = max(1, math.ceil(salto / PASO_MAXIMO_DEG))
    tramos = [interpolar(inicio, fin, i / cantidad) for i in range(1, cantidad + 1)]
    anterior = inicio
    for tramo in tramos:
        # Muestreo de extremos y puntos medios: los servos pueden llegar a
        # distinto tiempo. Esto comprueba altura de la ventosa, no colisiones.
        for pasos in product((0.0, 0.5, 1.0), repeat=4):
            q = [a + (b - a) * t for a, b, t in zip(anterior[:4], tramo[:4], pasos)]
            _, _, z, _ = cinematica_directa(q, ventosa=True)
            if z < z_objetivo - 5.0:
                raise ValueError('Se encontró un punto por debajo de la altura de aproximación')
        anterior = tramo
    return tramos


def esperar_tramo(nodo, objetivo_articular, enviado, *, tolerancia=TOLERANCIA_DEG, lecturas=3):
    plazo = enviado + 4.0
    consecutivas = 0
    ultima = enviado
    while rclpy.ok() and time.monotonic() < plazo:
        rclpy.spin_once(nodo, timeout_sec=0.05)
        if nodo.ultimo_estado <= ultima:
            continue
        ultima = nodo.ultimo_estado
        error = max(abs(a - b) for a, b in zip(nodo.estado[:4], objetivo_articular[:4]))
        consecutivas = consecutivas + 1 if error <= tolerancia else 0
        if consecutivas == lecturas:
            return
    raise ValueError('El brazo no confirmó la llegada a un tramo. No se enviarán más metas.')


def confirmar_velocidad(nodo, publicador):
    estados = []
    suscripcion = nodo.create_subscription(
        String, '/pincher/status', lambda mensaje: estados.append(mensaje.data), 10,
    )
    try:
        plazo = time.monotonic() + 2.0
        while (publicador.get_subscription_count() == 0 or
               nodo.count_publishers('/pincher/status') == 0) and time.monotonic() < plazo:
            rclpy.spin_once(nodo, timeout_sec=0.05)
        if publicador.get_subscription_count() != 1:
            raise ValueError('Falta el receptor de velocidad o hay más de uno')
        publicador.publish(UInt32(data=VELOCIDAD_PRUEBA))
        confirmacion = f'Velocidad actualizada a {VELOCIDAD_PRUEBA} en 5/5 motores.'
        plazo = time.monotonic() + 2.0
        while rclpy.ok() and time.monotonic() < plazo:
            rclpy.spin_once(nodo, timeout_sec=0.05)
            if confirmacion in estados:
                return
        raise ValueError('El controlador no confirmó velocidad baja en los cinco motores')
    finally:
        nodo.destroy_subscription(suscripcion)



def verificar_controlador_real(nodo):
    estados = nodo.get_publishers_info_by_topic('/joint_states')
    comandos = nodo.get_subscriptions_info_by_topic('/pincher/command')
    controlador = [('pincher_controller', '/')]
    if ([(p.node_name, p.node_namespace) for p in estados] != controlador
            or [(s.node_name, s.node_namespace) for s in comandos] != controlador):
        raise ValueError('Debe haber un único pincher_controller para estado y comandos')
    if nodo.count_publishers('/pincher/vision/piezas') != 1:
        raise ValueError('Debe haber un único detector de piezas activo')
    if nodo.count_publishers('/pincher/command') != 0:
        raise ValueError('Cierra otros programas que publiquen comandos al Pincher')
    cliente = nodo.create_client(GetParameters, '/pincher_controller/get_parameters')
    try:
        if not cliente.wait_for_service(timeout_sec=1.0):
            raise ValueError('No responde el servicio de parámetros del controlador')
        peticion = GetParameters.Request(names=['use_hardware', 'home_on_startup'])
        respuesta = cliente.call_async(peticion)
        rclpy.spin_until_future_complete(nodo, respuesta, timeout_sec=1.0)
        resultado = respuesta.result() if respuesta.done() else None
        if resultado is None or [(v.type, v.bool_value) for v in resultado.values] != [
                (ParameterType.PARAMETER_BOOL, True), (ParameterType.PARAMETER_BOOL, False)]:
            raise ValueError('Se requiere use_hardware=true y home_on_startup=false')
    finally:
        nodo.destroy_client(cliente)


def ejecutar_tramos(nodo, publicador, tramos, *, subida=False):
    for indice, q in enumerate(tramos, 1):
        if not rclpy.ok() or time.monotonic() - nodo.ultimo_estado > 0.5:
            raise ValueError('Se perdió el estado articular')
        mensaje = JointState(name=ARTICULACIONES[:4], position=list(map(math.radians, q[:4])))
        mensaje.header.stamp = nodo.get_clock().now().to_msg()
        enviado = time.monotonic()
        publicador.publish(mensaje)
        if not publicador.wait_for_all_acked(timeout=Duration(seconds=1)):
            raise ValueError('No se confirmó la entrega de un tramo')
        intermedio_subida = subida and indice < len(tramos)
        esperar_tramo(
            nodo, q, enviado,
            tolerancia=TOLERANCIA_SUBIDA_INTERMEDIA_DEG if intermedio_subida else TOLERANCIA_DEG,
            lecturas=2 if intermedio_subida else 3,
        )
        print(f'Tramo {indice}/{len(tramos)} confirmado.', flush=True)


def trayectoria_vertical(inicio, x, y, z_inicial, cambio_z, phi):
    tramos = []
    anterior = inicio
    cantidad = math.ceil(abs(cambio_z) / 2.0)
    z_final = z_inicial + cambio_z
    _, final = cinematica_inversa(x, y, z_final, phi, inicio, ventosa=True)
    if final is None:
        raise ValueError(f'Z={z_final:.1f} mm no es alcanzable manteniendo X, Y y phi')
    for indice in range(1, cantidad + 1):
        altura = z_inicial + cambio_z * indice / cantidad
        _, solucion = cinematica_inversa(x, y, altura, phi, anterior, ventosa=True)
        if solucion is None:
            raise ValueError(f'El recorrido vertical no tiene solución en Z={altura:.1f} mm')
        tramos.extend(trayectoria_real(anterior, solucion, min(altura, z_inicial)))
        anterior = solucion['q']
    return tramos


def trayectoria_subida(inicio, x, y, z_inicial, phi_inicial):
    """Busca una subida continua a XY fijo dentro de los límites articulares."""
    tramos = []
    anterior = inicio
    phi = phi_inicial
    cantidad = math.ceil(SUBIDA_MM / 2.0)
    for indice in range(1, cantidad + 1):
        altura = z_inicial + SUBIDA_MM * indice / cantidad
        candidatas = []
        for cambio in range(-5, 6):
            inclinacion = phi + cambio
            soluciones, _ = cinematica_inversa(
                x, y, altura, inclinacion, anterior, ventosa=True,
            )
            for solucion in soluciones:
                salto = max(abs(a - b) for a, b in zip(anterior[:4], solucion['q'][:4]))
                if solucion['valida'] and salto <= PASO_MAXIMO_DEG:
                    candidatas.append((inclinacion, solucion))
        candidatas.sort(key=lambda par: (abs(par[0] - phi_inicial), par[1]['distancia']))
        for inclinacion, solucion in candidatas:
            try:
                segmento = trayectoria_real(anterior, solucion, altura - SUBIDA_MM / cantidad)
            except ValueError:
                continue
            tramos.extend(segmento)
            anterior = solucion['q']
            phi = inclinacion
            break
        else:
            raise ValueError(f'No se encontró una subida continua a X,Y fijos en Z={altura:.1f} mm')
    return tramos, phi


def esperar_enter_etapa(nodo, aviso):
    print(aviso, flush=True)
    while rclpy.ok():
        rclpy.spin_once(nodo, timeout_sec=0.05)
        if select.select([sys.stdin], [], [], 0)[0]:
            linea = sys.stdin.readline()
            if not linea:
                return False
            if not linea.strip():
                return True
    return False


def verificar_postura_etapa(nodo, anterior):
    instante = time.monotonic()
    while rclpy.ok() and nodo.ultimo_estado <= instante:
        if time.monotonic() - instante > 0.5:
            raise ValueError('Falta una lectura articular nueva antes de mover el brazo')
        rclpy.spin_once(nodo, timeout_sec=0.05)
    if not rclpy.ok():
        raise ValueError('El controlador dejó de responder')
    if max(abs(a - b) for a, b in zip(nodo.estado[:4], anterior[:4])) > TOLERANCIA_DEG:
        raise ValueError('El brazo se apartó de la postura esperada')


def enviar_aproximacion_real(nodo, args):
    verificar_controlador_real(nodo)
    publicador = nodo.create_publisher(JointState, '/pincher/command', 1)
    velocidad = nodo.create_publisher(UInt32, '/pincher/profile_velocity', 1)
    try:
        plazo = time.monotonic() + 2.0
        while publicador.get_subscription_count() == 0 and time.monotonic() < plazo:
            rclpy.spin_once(nodo, timeout_sec=0.05)
        if publicador.get_subscription_count() != 1:
            raise ValueError('No se pudo confirmar un único receptor del comando real')
        confirmar_velocidad(nodo, velocidad)
        # Procesar detecciones y estados llegados durante la validación del controlador.
        for _ in range(6):
            rclpy.spin_once(nodo, timeout_sec=0.02)
        ahora = time.monotonic()
        if ahora - nodo.ultimo_estado > 0.5 or ahora - nodo.ultima_deteccion > 0.5:
            raise ValueError('La posición del brazo o la detección dejaron de actualizarse')
        x, y, z = objetivo(nodo.detecciones, args.z_mesa_mm, args.aproximacion_mm, args.pieza)
        _, solucion = cinematica_inversa(x, y, z, args.phi_deg, nodo.estado, ventosa=True)
        if solucion is None:
            raise ValueError('La detección actual no tiene solución dentro de límites')
        tramos = trayectoria_real(nodo.estado, solucion, z)
        print(f'Aproximación a ({x:.1f}, {y:.1f}, {z:.1f}) mm en {len(tramos)} tramos '
              f'a velocidad DYNAMIXEL {VELOCIDAD_PRUEBA}.', flush=True)
        ejecutar_tramos(nodo, publicador, tramos)
        if not esperar_enter_etapa(
            nodo, 'Aproximación confirmada. Pulsa Enter para bajar 15 mm, o Ctrl+C para terminar.',
        ):
            return
        verificar_postura_etapa(nodo, solucion['q'])
        descenso = trayectoria_vertical(nodo.estado, x, y, z, -DESCENSO_MM, args.phi_deg)
        z_descenso = z - DESCENSO_MM
        print(f'Descendiendo a Z={z_descenso:.1f} mm sin cambiar X, Y ni phi.', flush=True)
        ejecutar_tramos(nodo, publicador, descenso)

        if not esperar_enter_etapa(
            nodo, 'Descenso confirmado. Pulsa Enter para solicitar subir 150 mm, o Ctrl+C para terminar.',
        ):
            return
        verificar_postura_etapa(nodo, descenso[-1])
        try:
            subida, phi_final = trayectoria_subida(nodo.estado, x, y, z_descenso, args.phi_deg)
        except ValueError as error:
            print(f'Subida rechazada: {error}. La ventosa mantiene la postura.', flush=True)
            return
        print(f'Subiendo a Z={z_descenso + SUBIDA_MM:.1f} mm con phi final={phi_final:.0f}°.', flush=True)
        ejecutar_tramos(nodo, publicador, subida, subida=True)
        print('Subida confirmada. Fin de la prueba.', flush=True)
    finally:
        nodo.destroy_publisher(velocidad)
        nodo.destroy_publisher(publicador)



def leer_objetivo(nodo, args):
    plazo = time.monotonic() + 5.0
    error_vision = 'No llegaron mensajes de /pincher/vision/piezas'
    while rclpy.ok() and time.monotonic() < plazo:
        rclpy.spin_once(nodo, timeout_sec=0.2)
        if nodo.detecciones is None:
            continue
        try:
            x, y, z = objetivo(nodo.detecciones, args.z_mesa_mm, args.aproximacion_mm, args.pieza)
        except ValueError as error:
            error_vision = str(error)
            continue
        inicio = [0.0] * len(ARTICULACIONES) if args.desde_cero else nodo.estado
        if inicio is not None:
            break
        error_vision = (
            'Falta /joint_states. Comprueba que el controlador real esté activo en el dominio 23, '
            'o usa --ensayo-real --desde-cero para visualizar con el brazo desconectado.'
        )
    else:
        raise ValueError(error_vision)
    return x, y, z, inicio


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pieza', choices=('union', 'tee', 'codo'), default='union',
                        help='Clase que se toma de la visión. Por defecto, union.')
    parser.add_argument('--z-mesa-mm', type=float, default=6.0,
                        help='Cota medida de la cara superior del círculo verde en baseFija_link.')
    parser.add_argument('--aproximacion-mm', type=float, default=60.0)
    parser.add_argument('--phi-deg', type=float, default=180.0,
                        help='Inclinación de prueba del extremo del brazo, hacia abajo a 180 grados.')
    modos = parser.add_mutually_exclusive_group()
    modos.add_argument('--ensayo-real', action='store_true',
                       help='Abrir RViz y ensayar la ventosa vertical al pulsar Enter.')
    modos.add_argument('--robot-real', action='store_true',
                       help='Solicitar una aproximación vertical solo si supera las comprobaciones.')
    modos.add_argument('--ver-recorrido', action='store_true',
                       help='Dibujar en RViz el recorrido geométrico, sin mover el brazo.')
    modos.add_argument('--diagnostico', action='store_true',
                        help='Mostrar soluciones geométricas aunque excedan límites, sin consigna.')
    parser.add_argument('--desde-cero', action='store_true',
                        help='Iniciar en cero sin /joint_states, solo en una vista previa.')
    parser.add_argument('--con-tecla', action='store_true',
                        help='Esperar Enter antes de tomar la detección y animar una vez.')
    args = parser.parse_args()
    if args.robot_real or args.ensayo_real:
        if os.environ.get('ROS_DOMAIN_ID') != '23':
            parser.error('La aproximación real y su ensayo requieren ROS_DOMAIN_ID=23')
        args.z_mesa_mm, args.aproximacion_mm, args.phi_deg = 6.0, 60.0, 180.0
    if args.con_tecla and not args.ver_recorrido:
        parser.error('--con-tecla requiere --ver-recorrido')
    if args.desde_cero and not (args.ver_recorrido or args.ensayo_real):
        parser.error('--desde-cero requiere --ver-recorrido o --ensayo-real')
    valores = [args.z_mesa_mm, args.aproximacion_mm, args.phi_deg]
    if not all(math.isfinite(valor) for valor in valores) or args.aproximacion_mm <= 0:
        parser.error('Usa medidas finitas y una distancia de aproximación positiva')

    if args.con_tecla or args.robot_real:
        try:
            aviso = ('Pulsa Enter para iniciar la aproximación vertical del robot REAL: ' if args.robot_real
                     else 'Pulsa Enter para tomar una detección y probar la aproximación: ')
            while input(aviso):
                pass
        except (EOFError, KeyboardInterrupt):
            print('Prueba cancelada.')
            return 0

    rclpy.init()
    nodo = Lectura()
    recursos = ExitStack()
    try:
        if args.ensayo_real:
            modelo, rviz = recursos.enter_context(abrir_visualizador())
            while esperar_enter_en_vista(nodo, modelo, rviz, desde_cero=args.desde_cero):
                try:
                    x, y, z, inicio = leer_objetivo(nodo, args)
                except ValueError as error:
                    print(f'Ensayo en espera: {error}', flush=True)
                else:
                    break
            else:
                return 0
        else:
            x, y, z, inicio = leer_objetivo(nodo, args)
        if args.robot_real:
            enviar_aproximacion_real(nodo, args)
            return 0
        print(f'Objetivo suction_tcp en baseFija_link: X={x:.1f}, Y={y:.1f}, Z={z:.1f} mm, '
              f'phi={args.phi_deg:g} grados')
        if args.desde_cero:
            print('Postura inicial de vista previa: cero grados en las cinco articulaciones.')
        soluciones, mejor = cinematica_inversa(
            x, y, z, args.phi_deg, inicio,
            solo_geometria=args.ver_recorrido or args.diagnostico or args.ensayo_real, ventosa=True,
        )
        if args.ensayo_real:
            if mejor is None:
                raise ValueError('La geometría no alcanza esa posición con la ventosa vertical')
            rechazos = list(mejor['errores'])
            if mejor['valida']:
                try:
                    trayectoria_real(inicio, mejor, z)
                except ValueError as error:
                    rechazos.append(str(error))
            if rechazos:
                print('Ensayo rechazado para el brazo real: ' + '; '.join(rechazos), flush=True)
                mejor = dict(mejor, valida=False)
            else:
                print('Ensayo aceptado por las comprobaciones de trayectoria.', flush=True)
            print('Animando en RViz sin enviar comandos al brazo.', flush=True)
            animar_modelo(nodo, inicio, mejor, modelo, rviz, repetir=False)
            return 0
        if args.ver_recorrido:
            if mejor is None:
                raise ValueError('No hay recorrido geométrico para esta inclinación')
            print('Ángulos finales [°]:', [round(q, 2) for q in mejor['q']])
            for error in mejor['errores']:
                print(error)
            publicar_recorrido(nodo, inicio, mejor, repetir=not args.con_tecla)
            return 0
        if args.diagnostico:
            mostrar_geometria(soluciones)
            return 0
        if mejor is None:
            alternativas = [phi for phi in range(-180, 181, 5)
                            if cinematica_inversa(x, y, z, phi, inicio, ventosa=True)[1] is not None]
            if alternativas:
                print(f'Otras inclinaciones con solución (grados, muestreo cada 5): {alternativas}')
            raise ValueError('No hay solución válida para esta pose con los límites actuales')
        carga = json.dumps(dict(name=ARTICULACIONES, position=list(map(math.radians, mejor['q']))))
        print('Consigna para simulación. Comprueba primero que use_hardware sea false.')
        print('ros2 topic pub --once /pincher/command sensor_msgs/msg/JointState '
              + shlex.quote(carga))
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    except (OSError, ValueError, KeyError, TypeError, xacro.XacroException) as error:
        print(f'Prueba sin consigna: {error}', file=sys.stderr)
        return 1
    finally:
        recursos.close()
        nodo.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
