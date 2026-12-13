#!/usr/bin/env python3
"""Actividad 15: coreografia "Pedro Pedro Pedro" para el PhantomX Pincher.

  python3 coreografia_pedro.py --probar   -> valida y grafica (sin ROS, sin robot)
  python3 coreografia_pedro.py            -> ejecuta (simulacion o robot real)
"""
import math
import shutil
import subprocess
import sys
import time
from pathlib import Path

# ---------------- Musica (medida sobre Audio_pedro.mp3) ----------------
BPM = 151.0
FASE = 0.18                      # s: instante del beat 0 dentro del audio
T_BEAT = 60.0 / BPM              # 0.397 s por beat; un compas = 4 beats
AUDIO = Path(__file__).parent / 'Audio_pedro.mp3'
RETRASO_AUDIO = 0.0              # s: si la musica arranca tarde, sube este valor

# ---------------- Ejecucion ----------------
RATE = 20.0                      # Hz de envio de consignas
VEL_SEGURA = 100                 # velocidad (AX-12A) para ir a HOME
VEL_DANZA = 400                  # velocidad durante la coreografia
ACTIVAR_TORQUE = True            # activa el torque automaticamente

NOMBRES = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']
HOME = [0.0, 0.0, 0.0, 0.0, 0.0]                         # posicion segura (grados)
LIM = [(-150, 150), (-75, 30), (-85, 60), (-80, 90), (-60, 30)]   # limites de la coreografia
MAX_VEL = [150, 150, 150, 150, 220]                      # grados/s permitidos
TCP_Z_MIN = 150.0                                        # mm (marco DH): evita chocar con la base

# ---------------- Movimientos ----------------
# Cada articulacion oscila: q = c + A*cos(2*pi*(beats_desde_inicio/P + fase))
# (c, A, P, fase): centro (grados), amplitud (grados), periodo (beats), fase (vueltas)
INTRO      = [(0, 10, 8, 0.0), (0, 5, 4, 0.25), (0, 5, 4, 0.75), (0, 8, 2, 0.0), (8, 8, 4, 0.5)]
VERSO      = [(0, 20, 8, 0.0), (6, 8, 2, 0.5), (6, 10, 2, 0.0), (0, 12, 2, 0.25), (8, 14, 2, 0.5)]
ESTRIBILLO = [(0, 28, 4, 0.0), (8, 12, 2, 0.5), (8, 14, 2, 0.0), (0, 16, 2, 0.25), (10, 25, 2, 0.5)]
ESTRIB_2   = [(0, 32, 4, 0.0), (8, 12, 2, 0.5), (8, 14, 2, 0.0), (0, 18, 2, 0.25), (10, 25, 2, 0.5)]
PUENTE     = [(0, 32, 8, 0.25), (5, 8, 4, 0.0), (5, 8, 4, 0.5), (0, 16, 4, 0.5), (10, 12, 2, 0.5)]
CALMA      = [(0, 12, 8, 0.0), (4, 5, 4, 0.5), (4, 6, 4, 0.0), (0, 10, 4, 0.25), (5, 5, 4, 0.5)]
SUBIDA     = [(0, 20, 4, 0.0), (8, 10, 2, 0.5), (8, 12, 2, 0.0), (0, 14, 2, 0.25), (10, 20, 2, 0.5)]
POSE_PAUSA = [0, 8, 8, 5, 30]          # pose congelada en el silencio del estribillo

# (beat de inicio, nombre, movimiento, mitad de la mezcla en beats)
SECCIONES = [
    (0.0,   'intro',          INTRO,      0.0),
    (40.0,  'verso 1',        VERSO,      1.0),
    (106.0, 'ESTRIBILLO 1',   ESTRIBILLO, 1.0),
    (137.0, 'pausa',          POSE_PAUSA, 0.6),
    (138.4, 'ESTRIBILLO 1b',  ESTRIBILLO, 0.6),
    (169.2, 'verso 2',        PUENTE,     1.0),
    (211.0, 'calma',          CALMA,      1.0),
    (232.0, 'subida',         SUBIDA,     1.0),
    (238.0, 'ESTRIBILLO 2',   ESTRIB_2,   1.0),
]
B_ENTRADA = 7.0      # beats que tarda en llegar a toda la amplitud
B_SALIDA = 8.0       # beats finales de regreso suave a HOME
B_FIN = 306.0        # beat en que termina (121.8 s)


def suave(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3 - 2 * x)


def movimiento(mov, b_rel):
    if len(mov) == 5 and not isinstance(mov[0], tuple):
        return [float(v) for v in mov]
    return [c + A * math.cos(2 * math.pi * (b_rel / P + fase)) for c, A, P, fase in mov]


def coreografia(b, recortar=True):
    """Posicion deseada (grados) en el beat b."""
    # seccion actual y mezcla suave con la anterior en cada cambio
    idx = max(i for i, s in enumerate(SECCIONES) if b >= s[0] - 1e-9) if b >= 0 else 0
    q = movimiento(SECCIONES[idx][2], b - SECCIONES[idx][0])
    for i, (b0, _, mov, mitad) in enumerate(SECCIONES):
        if i == 0 or mitad == 0:
            continue
        w = suave((b - (b0 - mitad)) / (2 * mitad))
        if 0 < w < 1:
            anterior = movimiento(SECCIONES[i - 1][2], b - SECCIONES[i - 1][0])
            nuevo = movimiento(mov, b - b0)
            q = [(1 - w) * p + w * n for p, n in zip(anterior, nuevo)]
    # entrada y salida suaves desde/hacia HOME
    g = suave((b - 1.0) / B_ENTRADA) * suave((B_FIN - b) / B_SALIDA)
    q = [h + g * (v - h) for h, v in zip(HOME, q)]
    if recortar:
        q = [max(lo, min(hi, v)) for v, (lo, hi) in zip(q, LIM)]
    return q


# ---------------- Cinematica directa (solo para verificar seguridad) ----------------
DH = [(44.17, 0.0, -90.0, 0.0), (0.0, -104.74, 0.0, 90.0),
      (0.0, -104.50, 0.0, 0.0), (0.0, 0.0, 90.0, -90.0)]


def altura_tcp(q):
    def dh(th, d, a, al):
        th, al = math.radians(th), math.radians(al)
        ct, st, ca, sa = math.cos(th), math.sin(th), math.cos(al), math.sin(al)
        return [[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st],
                [0, sa, ca, d], [0, 0, 0, 1]]
    T = [[float(i == j) for j in range(4)] for i in range(4)]
    for qi, (d, a, al, off) in zip(q[:4], DH):
        M = dh(qi + off, d, a, al)
        T = [[sum(T[i][k] * M[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
    return T[2][3] + 73.54 * T[2][2]


def validar(grafica=False):
    n = int((FASE + B_FIN * T_BEAT) * RATE) + 1
    ts = [k / RATE for k in range(n)]
    qs = [coreografia((t - FASE) / T_BEAT) for t in ts]
    crudo = [coreografia((t - FASE) / T_BEAT, recortar=False) for t in ts]
    ok = True
    print(f'Duracion: {B_FIN * T_BEAT + FASE:.1f} s   (minimo exigido: 45 s)')
    print(f'Inicio: {[round(v, 2) for v in qs[0]]}   Final: {[round(v, 2) for v in qs[-1]]}')
    print(f'{"articulacion":10s} {"min":>7s} {"max":>7s} {"vel max":>9s}   (grados, grados/s)')
    for j, nombre in enumerate(NOMBRES):
        col = [q[j] for q in qs]
        vel = max(abs(col[k + 1] - col[k]) * RATE for k in range(len(col) - 1))
        excede = min(c[j] for c in crudo) < LIM[j][0] - 1e-6 or max(c[j] for c in crudo) > LIM[j][1] + 1e-6
        marca = ''
        if vel > MAX_VEL[j]:
            marca, ok = '  <-- MUY RAPIDO', False
        if excede:
            marca += '  (se recorta al limite)'
        print(f'{nombre:10s} {min(col):7.1f} {max(col):7.1f} {vel:9.1f}{marca}')
    z = min(altura_tcp(q) for q in qs)
    print(f'Altura minima de la herramienta: {z:.0f} mm (minimo permitido {TCP_Z_MIN:.0f})')
    if z < TCP_Z_MIN:
        ok = False
        print('   <-- DEMASIADO BAJA')
    print('VALIDACION:', 'CORRECTA' if ok else 'REVISAR')
    if grafica:
        import matplotlib.pyplot as plt
        fig, ejes = plt.subplots(5, 1, figsize=(13, 9), sharex=True)
        for j, (eje, nombre) in enumerate(zip(ejes, NOMBRES)):
            eje.plot(ts, [q[j] for q in qs])
            eje.set_ylabel(f'{nombre} (°)')
            eje.grid(True)
            for b0, nom, _, _ in SECCIONES:
                eje.axvline(FASE + b0 * T_BEAT, color='r', lw=0.6, ls='--')
                if j == 0:
                    eje.text(FASE + b0 * T_BEAT + 0.3, LIM[0][1] * 0.9, nom, fontsize=7, rotation=0)
        ejes[-1].set_xlabel('tiempo (s)')
        fig.suptitle('Coreografia planeada (lineas rojas = cambios de seccion)')
        fig.tight_layout()
        salida = Path(__file__).parent / 'coreografia.png'
        fig.savefig(salida, dpi=130)
        print('Grafica guardada en', salida)
    return ok


# ---------------- Ejecucion ----------------
def reproducir_audio():
    if not AUDIO.exists():
        print(f'AVISO: no encuentro {AUDIO}. La coreografia correra sin musica.')
        return None
    for exe, args in [('ffplay', ['-nodisp', '-autoexit', '-loglevel', 'quiet']),
                      ('mpv', ['--no-video', '--really-quiet']),
                      ('mpg123', ['-q']),
                      ('cvlc', ['--play-and-exit', '--quiet'])]:
        if shutil.which(exe):
            return subprocess.Popen([exe, *args, str(AUDIO)])
    print('AVISO: no hay reproductor de audio. Instala uno: sudo apt install mpg123')
    return None


def ejecutar():
    import rclpy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import UInt32
    from std_srvs.srv import SetBool

    rclpy.init()
    nodo = rclpy.create_node('coreografia')
    pub = nodo.create_publisher(JointState, '/pincher/command', 10)
    pub_vel = nodo.create_publisher(UInt32, '/pincher/profile_velocity', 10)
    cli = nodo.create_client(SetBool, '/pincher/torque_enable')

    def esperar(seg):
        t0 = time.monotonic()
        while time.monotonic() - t0 < seg:
            rclpy.spin_once(nodo, timeout_sec=0.05)

    def enviar(q):
        msg = JointState()
        msg.name = NOMBRES
        msg.position = [math.radians(v) for v in q]
        pub.publish(msg)

    def velocidad(v):
        for _ in range(2):
            pub_vel.publish(UInt32(data=int(v)))
            esperar(0.1)

    while pub.get_subscription_count() == 0:
        rclpy.spin_once(nodo, timeout_sec=0.1)

    audio = None
    try:
        velocidad(VEL_SEGURA)
        if ACTIVAR_TORQUE and cli.wait_for_service(timeout_sec=2.0):
            fut = cli.call_async(SetBool.Request(data=True))
            rclpy.spin_until_future_complete(nodo, fut, timeout_sec=3.0)
            print('Torque:', fut.result().message if fut.result() else 'sin respuesta')
        print('Yendo a HOME...')
        enviar(HOME)
        esperar(4.0)
        velocidad(VEL_DANZA)
        for n in (3, 2, 1):
            print(f'Empieza en {n}...')
            esperar(1.0)
        print('Coreografia en marcha')
        audio = reproducir_audio()
        t0 = time.monotonic()
        siguiente = t0
        ultima = None
        while True:
            t = time.monotonic() - t0 - RETRASO_AUDIO
            b = (t - FASE) / T_BEAT
            if b >= B_FIN:
                break
            enviar(coreografia(b) if t >= 0 else HOME)
            seccion = max((s for s in SECCIONES if b >= s[0]), default=SECCIONES[0], key=lambda s: s[0])[1]
            if seccion != ultima:
                print(f'  {t:6.1f} s  {seccion}')
                ultima = seccion
            siguiente += 1.0 / RATE
            while time.monotonic() < siguiente:
                rclpy.spin_once(nodo, timeout_sec=0.005)
        enviar(HOME)
        print('Fin: de vuelta en HOME.')
    except KeyboardInterrupt:
        print('Cancelado: regresando a HOME despacio.')
    finally:
        if audio and audio.poll() is None:
            audio.terminate()
        velocidad(VEL_SEGURA)
        enviar(HOME)
        esperar(2.0)
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    if '--probar' in sys.argv:
        validar(grafica=True)
    else:
        if not validar():
            raise SystemExit('La validacion fallo: corrige los parametros antes de ejecutar.')
        ejecutar()