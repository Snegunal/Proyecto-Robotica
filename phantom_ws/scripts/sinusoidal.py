import csv
import math
import time
from pathlib import Path

import rclpy
from sensor_msgs.msg import JointState

ARTICULACION = 'elbow'     
Q0 = 0.0                 
AMPLITUDES = [20.0, 35.0]  # grados
FRECUENCIAS = [0.1, 0.2]  # Hz
CICLOS = 3                 # periodos completos por prueba
RATE = 50.0                # Hz: frecuencia de envio de consignas

LIMITES = {'waist': (-150, 150), 'shoulder': (-110, 40),
           'elbow': (-139, 139), 'wrist': (-98, 103)}
CARPETA = Path(__file__).parent

# Validacion: todas las pruebas deben quedar dentro de los limites
lo, hi = LIMITES[ARTICULACION]
for A in AMPLITUDES:
    if not (lo <= Q0 - A and Q0 + A <= hi):
        raise SystemExit(f'Amplitud {A} fuera de limites [{lo}, {hi}] para {ARTICULACION}')

rclpy.init()
nodo = rclpy.create_node('sinusoidal')
pub = nodo.create_publisher(JointState, '/pincher/command', 10)
pos = {}


def leer(msg):
    pos.update(zip(msg.name, msg.position))


nodo.create_subscription(JointState, '/joint_states', leer, 10)
while pub.get_subscription_count() == 0:
    rclpy.spin_once(nodo, timeout_sec=0.1)
while ARTICULACION not in pos:
    rclpy.spin_once(nodo, timeout_sec=0.1)


def enviar(grados):
    msg = JointState()
    msg.name = [ARTICULACION]
    msg.position = [math.radians(grados)]
    pub.publish(msg)


def esperar_estable(timeout=10.0):
    t0 = time.monotonic()
    ref, t_ref = None, t0
    while time.monotonic() - t0 < timeout:
        rclpy.spin_once(nodo, timeout_sec=0.05)
        p = pos[ARTICULACION]
        if ref is None or abs(p - ref) > math.radians(0.15):
            ref, t_ref = p, time.monotonic()
        elif time.monotonic() - t_ref >= 0.6 and time.monotonic() - t0 >= 0.8:
            return


def prueba(A, f):
    duracion = CICLOS / f
    t, des, med = [], [], []
    dt = 1.0 / RATE
    t0 = time.monotonic()
    siguiente = t0
    while True:
        rclpy.spin_once(nodo, timeout_sec=0)   # lee el estado mas reciente
        ahora = time.monotonic() - t0
        if ahora > duracion:
            break
        q = Q0 + A * math.sin(2 * math.pi * f * ahora)
        enviar(q)
        t.append(ahora)
        des.append(q)
        med.append(math.degrees(pos[ARTICULACION]))
        siguiente += dt
        while time.monotonic() < siguiente:
            rclpy.spin_once(nodo, timeout_sec=0.005)
    return t, des, med


input(f'Articulacion {ARTICULACION}. Torque ON, velocidad 300 en la GUI y area despejada. '
      'Enter para empezar (Ctrl+C cancela): ')

resultados = []
try:
    for A in AMPLITUDES:
        for f in FRECUENCIAS:
            print(f'Prueba A={A} grados, f={f} Hz ...')
            enviar(Q0)
            esperar_estable()
            t, des, med = prueba(A, f)
            err = [d - m for d, m in zip(des, med)]
            emax = max(abs(e) for e in err)
            rmse = math.sqrt(sum(e * e for e in err) / len(err))
            print(f'   error maximo = {emax:.3f} grados   RMSE = {rmse:.3f} grados')
            nombre = f'sin_A{A:g}_f{f:g}'
            with open(CARPETA / (nombre + '.csv'), 'w', newline='') as fh:
                w = csv.writer(fh)
                w.writerow(['t_s', 'deseado_deg', 'medido_deg', 'error_deg'])
                for fila in zip(t, des, med, err):
                    w.writerow([round(x, 4) for x in fila])
            resultados.append((A, f, t, des, med, emax, rmse))
    enviar(Q0)
    esperar_estable()
except KeyboardInterrupt:
    print('Cancelado: se grafican las pruebas completadas.')

nodo.destroy_node()
rclpy.shutdown()

with open(CARPETA / 'sinusoidal_resumen.csv', 'w', newline='') as fh:
    w = csv.writer(fh)
    w.writerow(['amplitud_deg', 'frecuencia_hz', 'error_max_deg', 'rmse_deg'])
    for A, f, _, _, _, emax, rmse in resultados:
        w.writerow([A, f, round(emax, 3), round(rmse, 3)])

try:
    import matplotlib.pyplot as plt
    fig, ejes = plt.subplots(2, 2, figsize=(12, 8))
    for eje, (A, f, t, des, med, emax, rmse) in zip(ejes.flat, resultados):
        eje.plot(t, des, 'k--', label='deseado')
        eje.plot(t, med, label='medido')
        eje.set_title(f'A={A:g}°, f={f:g} Hz  |  emax={emax:.2f}°, RMSE={rmse:.2f}°')
        eje.set_xlabel('tiempo (s)')
        eje.set_ylabel(f'{ARTICULACION} (grados)')
        eje.grid(True)
        eje.legend()
    fig.tight_layout()
    fig.savefig(CARPETA / 'sinusoidal.png', dpi=150)
    print('Grafica guardada en', CARPETA / 'sinusoidal.png')
    plt.show()
except ImportError:
    print('Falta matplotlib: sudo apt install python3-matplotlib (los CSV ya se guardaron)')