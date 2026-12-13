import csv
import statistics
import sys
from pathlib import Path

import matplotlib
import matplotlib.pyplot as plt

ARCHIVO = Path(__file__).parent / (sys.argv[1] if len(sys.argv) > 1 else 'calibracion.csv')
NOMBRES = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']

datos = {n: [] for n in NOMBRES}
with open(ARCHIVO) as f:
    for fila in csv.DictReader(f):
        datos[fila['articulacion']].append(
            (float(fila['deseado_deg']), float(fila['medido_deg']), float(fila['error_deg'])))

print(f'{"articulacion":12s} {"error max":>10s} {"error medio":>12s} {"desv.":>7s}   (grados)')
offsets = []
fig, ejes = plt.subplots(2, 3, figsize=(13, 8))
for eje, nombre in zip(ejes.flat, NOMBRES):
    filas = datos[nombre]
    if not filas:
        offsets.append(0.0)
        continue
    des = [d for d, m, e in filas]
    med = [m for d, m, e in filas]
    err = [e for d, m, e in filas]
    maximo = max(err, key=abs)
    medio = statistics.mean(err)
    desv = statistics.pstdev(err)
    offsets.append(round(medio, 2))
    print(f'{nombre:12s} {maximo:10.3f} {medio:12.3f} {desv:7.3f}')
    eje.plot(des, des, 'k--', label='ideal')
    eje.plot(des, med, 'o-', label='medido')
    eje.set_title(nombre)
    eje.set_xlabel('deseado (grados)')
    eje.set_ylabel('medido (grados)')
    eje.grid(True)
    eje.legend()
ejes.flat[5].axis('off')
fig.tight_layout()
salida = ARCHIVO.with_suffix('.png')
fig.savefig(salida, dpi=150)
print('\nGrafica guardada en', salida)
print('\nCorreccion de cero (error medio, en grados), para usar como zero_offsets_deg:')
print(offsets)
if matplotlib.get_backend().lower() != 'agg':
    plt.show()