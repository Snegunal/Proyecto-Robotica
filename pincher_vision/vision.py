"""Visión de la etapa 1. Las coordenadas son candidatas para revisión."""
import argparse
import json
from pathlib import Path
import time

import yaml

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

CLASES = {'1': 'codo', '2': 'tee', '3': 'union'}
VENTANA = 'Pincher P1 | 1 codo   2 tee   3 union   s guardar foto   q salir'


def contornos(imagen, umbral):
    gris = cv2.cvtColor(imagen, cv2.COLOR_BGR2GRAY)
    mascara = cv2.threshold(gris, umbral, 255, cv2.THRESH_BINARY)[1]
    kernel = np.ones((3, 3), np.uint8)
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, kernel)
    alto, ancho = gris.shape
    encontrados = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    for curva in encontrados:
        x, y, w, h = cv2.boundingRect(curva)
        if 300 <= cv2.contourArea(curva) <= alto * ancho * 0.35:
            if x > 1 and y > 1 and x + w < ancho - 1 and y + h < alto - 1:
                yield curva


def silueta(curva):
    centro, radio = cv2.minEnclosingCircle(curva)
    puntos = np.rint((curva - centro) * (29 / radio) + 32).astype(np.int32)
    return cv2.drawContours(np.zeros((65, 65), np.uint8), [puntos], -1, 1, -1)


def banco(curva):
    base = silueta(curva)
    variantes = []
    for grado in range(0, 360, 5):
        matriz = cv2.getRotationMatrix2D((32, 32), grado, 1)
        variantes.append(cv2.warpAffine(base, matriz, (65, 65), flags=cv2.INTER_NEAREST))
    return np.stack(variantes)


def es_anillo(curva, imagen, umbral):
    # La unión vertical tiene contorno circular y una abertura central oscura.
    (u, v), radio = cv2.minEnclosingCircle(curva)
    if cv2.contourArea(curva) < 0.82 * np.pi * radio**2:
        return False
    x, y = round(u), round(v)
    r = max(1, int(0.4 * radio))
    centro = imagen[y-r:y+r+1, x-r:x+r+1]
    gris = cv2.cvtColor(centro, cv2.COLOR_BGR2GRAY)
    return np.mean(gris <= umbral) > 0.85


def clasificar(curva, modelos):
    if len(modelos) < 3:
        return 'sin_modelos', None
    muestra = silueta(curva)
    resultados = []
    for nombre, variantes in modelos.items():
        inter = (variantes & muestra).sum(axis=(1, 2))
        total = (variantes | muestra).sum(axis=(1, 2))
        resultados.append((float(np.max(inter / total)), nombre))
    resultados.sort(reverse=True)
    mejor, nombre = resultados[0]
    if mejor < 0.82 or mejor - resultados[1][0] < 0.055:
        nombre = 'incierta'
    return nombre, round(mejor, 3)


def punto_interior(curva):
    # Entre los puntos con margen al borde, elegir el más cercano al centroide.
    x, y, w, h = cv2.boundingRect(curva)
    local = curva - np.array([x - 1, y - 1], np.int32)
    region = np.zeros((h + 2, w + 2), np.uint8)
    cv2.drawContours(region, [local], -1, 1, -1)
    distancia = cv2.distanceTransform(region, cv2.DIST_L2, 5)
    filas, columnas = np.where(distancia >= 0.8 * distancia.max())
    momentos = cv2.moments(local)
    cx = momentos['m10'] / momentos['m00']
    cy = momentos['m01'] / momentos['m00']
    i = np.argmin((columnas - cx)**2 + (filas - cy)**2)
    return int(columnas[i] + x - 1), int(filas[i] + y - 1)


def centro_ramal_tee(curva):
    """Localiza el centro del tubo perpendicular al tramo recto de la tee."""
    _, _, angulo = cv2.minAreaRect(curva)
    mascara = silueta(curva)
    origen, radio = cv2.minEnclosingCircle(curva)
    mejor = None
    for giro in (angulo, angulo + 90):
        rotacion = cv2.getRotationMatrix2D((32, 32), giro, 1)
        plana = cv2.warpAffine(mascara, rotacion, (65, 65), flags=cv2.INTER_NEAREST)
        anchos = plana.sum(axis=1)
        filas = np.flatnonzero(anchos >= 0.85 * anchos.max())
        bandas = np.split(filas, np.where(np.diff(filas) > 1)[0] + 1)
        for banda in bandas:
            if len(banda) < 3:
                continue
            inicio, fin = int(banda[0]), int(banda[-1])
            ancho = float(np.median(anchos[banda]))
            if ancho < 1.4 * len(banda):
                continue
            filas_ocupadas = np.flatnonzero(anchos)
            extremos = [(inicio, int(filas_ocupadas[0])), (fin, int(filas_ocupadas[-1]))]
            borde, punta = max(extremos, key=lambda par: abs(par[0] - par[1]))
            if abs(borde - punta) < 6:
                continue
            fila = round((borde + punta) / 2)
            columnas = np.flatnonzero(plana[fila])
            if not len(columnas):
                continue
            columna = (columnas[0] + columnas[-1]) / 2
            deshacer = cv2.invertAffineTransform(rotacion)
            u, v = origen + ((deshacer @ [columna, fila, 1]) - 32) * radio / 29
            punto = (round(u), round(v))
            margen = cv2.pointPolygonTest(curva, punto, True)
            puntaje = ancho * len(banda)
            if margen >= 0.08 * radio and (mejor is None or puntaje > mejor[0]):
                mejor = puntaje, punto
    return mejor[1] if mejor is not None else None


def calibracion(puntos):
    datos = np.asarray(puntos, dtype=np.float32)
    if datos.shape != (4, 4) or not np.isfinite(datos).all():
        raise ValueError('Se requieren cuatro filas [u, v, x_mm, y_mm]')
    uv, xy = np.ascontiguousarray(datos[:, :2]), np.ascontiguousarray(datos[:, 2:])
    for poligono in (uv, xy):
        if not cv2.isContourConvex(poligono) or cv2.contourArea(poligono) < 1:
            raise ValueError('Revisa las cuatro esquinas y su orden alrededor del área')
    return uv, cv2.getPerspectiveTransform(uv, xy)


def mapas_carta(config, robot=False):
    """Construye transformaciones independientes para la mesa y cada accesorio."""
    camara = config['camara']
    altura = float(camara['altura_mm'])
    referencia = float(camara['altura_referencia_mm'])
    if not np.isfinite([altura, referencia]).all() or min(altura, referencia) <= 0:
        raise ValueError('Las alturas de cámara deben ser positivas y finitas')
    puntos = np.asarray(camara['esquinas_px'], dtype=np.float32)
    if puntos.shape != (4, 2) or np.any(puntos < 0) or np.any(puntos >= [640, 480]):
        raise ValueError('Se requieren cuatro esquinas dentro de 640 x 480')
    carta = [[0, 0], [215.9, 0], [215.9, -279.4], [0, -279.4]]
    uv, matriz = calibracion(np.column_stack((puntos, carta)))
    if cv2.contourArea(uv, oriented=True) <= 0 or cv2.pointPolygonTest(uv, (320, 240), False) < 0:
        raise ValueError('Rodea el centro con la hoja y marca las esquinas en sentido horario')
    origen = cv2.perspectiveTransform(np.float32([[[320, 240]]]), matriz)[0, 0]
    matriz[:2] -= origen[:, None] * matriz[2]

    transformacion = np.eye(3)
    if robot:
        base = config['robot']
        if base['medido'] is not True:
            raise ValueError('Mide la transformación a link0 y configura robot.medido en true')
        angulo = np.deg2rad(float(base['rotacion_deg']))
        c, s = np.cos(angulo), np.sin(angulo)
        transformacion[:2] = [[c, -s, base['offset_x_mm']], [s, c, base['offset_y_mm']]]
        if not np.isfinite(transformacion).all():
            raise ValueError('Revisa los parámetros de la base del robot')

    mapas = {}
    for clase in ['mesa', *CLASES.values()]:
        h = 0.0 if clase == 'mesa' else float(config['altura_efectiva_mm'][clase])
        if not 0 <= h < altura:
            raise ValueError(f'Altura efectiva inválida para {clase}')
        factor = (altura - h) / referencia
        escala = np.diag([factor, factor, 1.0])
        mapas[clase] = (uv, transformacion @ escala @ matriz)
    return mapas


def calibracion_tablero(config):
    tablero = config['tablero']
    lado = float(tablero['lado_mm'])
    borde = float(tablero['x_borde_mm'])
    if not np.isfinite([lado, borde]).all() or lado <= 0:
        raise ValueError('El lado debe ser positivo y el desplazamiento debe ser finito')
    mitad = lado / 2
    plano = [[borde + lado, mitad], [borde + lado, -mitad],
             [borde, -mitad], [borde, mitad]]
    _, matriz = calibracion(np.column_stack((tablero['esquinas_px'], plano)))
    zona = config['zona']
    u, v = map(int, zona['centro_px'])
    radio = int(zona['radio_px'])
    if radio <= 0 or not (radio <= u < 640 - radio and radio <= v < 480 - radio):
        raise ValueError('La zona circular debe caber en la imagen de 640 x 480')
    contorno = cv2.ellipse2Poly((u, v), (radio, radio), 0, 0, 360, 4)
    return (np.float32(contorno), matriz), ((u, v), radio)


def posicion(punto, mapa):
    if mapa is None or cv2.pointPolygonTest(mapa[0], punto, False) < 0:
        return None
    xy = cv2.perspectiveTransform(np.float32([[punto]]), mapa[1])[0, 0]
    return [round(float(valor), 1) for valor in xy]


def detectar(curva, imagen, umbral, modelos, mapa, mapas=None):
    if es_anillo(curva, imagen, umbral):
        (u, v), _ = cv2.minEnclosingCircle(curva)
        return dict(clase='union', postura='de_pie', similitud=None,
                    uv_px=(round(u), round(v)), xy_mm=None, requiere_reorientacion=True)
    clase, parecido = clasificar(curva, modelos)
    uv = centro_ramal_tee(curva) if clase == 'tee' else punto_interior(curva)
    if uv is None:
        # Mostrar la silueta sin publicar un objetivo de agarre dudoso.
        return dict(clase=clase, postura='acostada', similitud=parecido,
                    uv_px=punto_interior(curva), xy_mm=None, requiere_reorientacion=False)
    conocida = clase in CLASES.values()
    if mapas and conocida:
        mapa = mapas[clase]
    return dict(clase=clase, postura='acostada' if conocida else None,
                similitud=parecido, uv_px=uv, xy_mm=posicion(uv, mapa) if conocida else None,
                requiere_reorientacion=False if conocida else None)


class Vision(Node):
    def __init__(self, args):
        super().__init__('pincher_vision')
        self.bridge = CvBridge()
        self.carpeta = args.datos
        self.carpeta.mkdir(parents=True, exist_ok=True)
        self.archivo = self.carpeta / 'modelos.json'
        plantillas = self.archivo if self.archivo.exists() else Path(__file__).with_name('plantillas.json')
        self.config = json.loads(plantillas.read_text()) if plantillas.exists() else {}
        self.modelos = {k: banco(np.int32(v)) for k, v in self.config.get('formas', {}).items()}
        self.mapa = None
        self.marco = None
        self.mapas = None
        self.zona = None
        umbral = self.config.get('umbral', 145)
        if args.tablero:
            montaje = yaml.safe_load(args.tablero.read_text())
            self.mapa, self.zona = calibracion_tablero(montaje)
            self.marco = 'baseFija_link'
            umbral = int(montaje['umbral'])
            if not 0 <= umbral <= 255:
                raise ValueError('El umbral debe estar entre 0 y 255')
        elif args.carta or args.robot:
            config = yaml.safe_load(args.config.read_text())
            self.mapas = mapas_carta(config, robot=args.robot)
            self.mapa = self.mapas['mesa']
            self.marco = 'link0' if args.robot else 'centro_imagen_provisional'
        elif args.esquinas is not None:
            self.mapa = calibracion(args.esquinas)
            self.marco = 'link0'
        self.salida = self.create_publisher(String, '/pincher/vision/piezas', 1)
        self.create_subscription(Image, '/image_raw', self.procesar, qos_profile_sensor_data)
        self.ultimo = time.monotonic()
        self.activo = True
        self.avisado = False
        cv2.namedWindow(VENTANA)
        cv2.createTrackbar('Umbral', VENTANA, umbral, 255, lambda _: None)
        cv2.setMouseCallback(VENTANA, self.clic)
        self.create_timer(0.5, self.vigilar)
        self.get_logger().info(f'Modelos cargados: {list(self.modelos)}. Esperando /image_raw')

    def clic(self, evento, x, y, flags, param):
        if evento == cv2.EVENT_LBUTTONDOWN:
            xy = posicion((x, y), self.mapa)
            detalle = f' -> {xy} mm ({self.marco})' if xy else ''
            self.get_logger().info(f'Pixel [{x}, {y}]{detalle}')

    def publicar(self, estado, piezas):
        contenido = dict(estado=estado, marco_xy=self.marco, piezas=piezas)
        self.salida.publish(String(data=json.dumps(contenido)))

    def vigilar(self):
        if time.monotonic() - self.ultimo > 2:
            self.publicar('sin_imagen', [])
            if not self.avisado:
                self.get_logger().warning('Sin imagen reciente en /image_raw')
                self.avisado = True
            if cv2.waitKey(1) == ord('q'):
                self.activo = False

    def procesar(self, msg):
        imagen = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.ultimo = time.monotonic()
        self.avisado = False
        if (msg.width, msg.height) != (640, 480):
            self.get_logger().error('Configura la Logitech en 640x480')
            self.activo = False
            return
        vista = imagen.copy()
        umbral = cv2.getTrackbarPos('Umbral', VENTANA)
        curvas = list(contornos(imagen, umbral))
        if self.zona is not None:
            curvas = [curva for curva in curvas
                      if cv2.pointPolygonTest(self.mapa[0], punto_interior(curva), False) >= 0]
        piezas = []
        if self.mapa:
            cv2.polylines(vista, [np.int32(self.mapa[0])], True, (255, 160, 0), 1)
        if self.marco == 'centro_imagen_provisional':
            cv2.drawMarker(vista, (320, 240), (255, 200, 0), cv2.MARKER_CROSS, 16, 2)
            cv2.putText(vista, 'Provisional | centro (0, 0) mm | +X derecha, +Y arriba',
                        (8, 465), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 200, 0), 1)
        for curva in curvas:
            pieza = detectar(curva, imagen, umbral, self.modelos, self.mapa, self.mapas)
            piezas.append(pieza)
            clase = pieza['clase']
            uv, xy = pieza['uv_px'], pieza['xy_mm']
            reorientar = pieza['requiere_reorientacion']
            color = (0, 220, 0) if reorientar is False else (0, 170, 255)
            cv2.drawContours(vista, [curva], -1, color, 2)
            if reorientar:
                clase = 'union de pie'
            elif reorientar is False:
                cv2.drawMarker(vista, uv, (0, 0, 255), cv2.MARKER_CROSS, 12, 2)
            x, y, _, _ = cv2.boundingRect(curva)
            texto = f'{clase} {xy} mm' if xy else f'{clase} {uv} px'
            cv2.putText(vista, texto, (min(x, 385), max(16, y-5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        self.publicar('detecciones' if piezas else 'sin_piezas', piezas)
        cv2.imshow(VENTANA, vista)
        tecla = chr(cv2.waitKey(1) & 255)
        if tecla in CLASES:
            if len(curvas) != 1:
                self.get_logger().warning('Deja una sola pieza completa y ajusta el umbral')
                return
            if es_anillo(curvas[0], imagen, umbral):
                self.get_logger().warning('Acuesta la pieza antes de guardar la plantilla')
                return
            nombre = CLASES[tecla]
            self.config.setdefault('formas', {})[nombre] = curvas[0].tolist()
            self.config['umbral'] = umbral
            temporal = self.archivo.with_suffix('.tmp')
            temporal.write_text(json.dumps(self.config))
            temporal.replace(self.archivo)
            self.modelos[nombre] = banco(curvas[0])
            self.get_logger().info(f'Plantilla guardada: {nombre}')
        elif tecla == 's':
            ruta = self.carpeta / f'captura_{time.time_ns()}.png'
            if cv2.imwrite(str(ruta), imagen):
                self.get_logger().info(str(ruta))
        elif tecla == 'q' or cv2.getWindowProperty(VENTANA, cv2.WND_PROP_VISIBLE) < 1:
            self.activo = False


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--datos', type=Path, default=Path.home() / '.ros' / 'pincher_vision')
    parser.add_argument('--config', type=Path, default=Path(__file__).with_name('config.yaml'))
    referencia = parser.add_mutually_exclusive_group()
    referencia.add_argument('--tablero', type=Path, help='YAML del tablero y la zona de trabajo')
    referencia.add_argument('--robot', action='store_true', help='Aplicar transformación medida a link0')
    referencia.add_argument('--carta', action='store_true', help='Medir desde el centro de imagen')
    referencia.add_argument('--esquinas', type=json.loads, help='Cuatro filas [u,v,x_mm,y_mm]')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    try:
        try:
            nodo = Vision(args)
        except (OSError, KeyError, ValueError, TypeError, yaml.YAMLError) as error:
            parser.error(f'Revisa la configuración: {error}')
        while rclpy.ok() and nodo.activo:
            rclpy.spin_once(nodo, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
