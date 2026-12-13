# ============================================================
# Laboratorio de Robotica
# Actividad 12 - Cinematica inversa
# Robot PhantomX Pincher
# ============================================================

import math


# ============================================================
# 1. PARAMETROS GEOMETRICOS DEL ROBOT [mm]
# ============================================================

# Geometría de phantom_ws/src/pincher_description/urdf/robot.xacro.
# En cero, los ejes de hombro, codo y muñeca quedan a 146, 245.5 y
# 345 mm sobre baseFija_link. El origen de tool queda a 418.54 mm.
BASE_X = 0.3125  # Eje de waist respecto a baseFija_link.
L1 = 146.0      # Plano base al eje del hombro.
L2 = 99.5       # Hombro a codo.
L3 = 99.5       # Codo a muñeca.
L4 = 73.54      # Muñeca a tool de la pinza de dos dedos.
VENTOSA_AXIAL_MM = 148.75   # Componente Z con la muñeca en cero.
VENTOSA_RADIAL_MM = -20.0   # Componente X en el plano del brazo.

TOL = 1e-9


# ============================================================
# 2. LIMITES ARTICULARES [grados]
# ============================================================

LIMITES = [
    (-150.0, 150.0),     # Base
    (-75.0,   30.0),     # Hombro
    (-130.0, 130.0),     # Codo: rango de ensayo dentro del URDF.
    (-80.0,   90.0),     # Muneca
    (-60.0,   30.0)      # Pinza
]

NOMBRES = [
    "Base",
    "Hombro",
    "Codo",
    "Muneca",
    "Pinza"
]


# ============================================================
# 3. FUNCIONES AUXILIARES
# ============================================================

def normalizar(angulo):

    return (angulo + 180.0) % 360.0 - 180.0


def verificar_limites(q):

    errores = []

    for nombre, angulo, limites in zip(NOMBRES, q, LIMITES):

        minimo, maximo = limites

        if not math.isfinite(angulo):

            errores.append(f"{nombre}: valor no finito")

        elif not minimo - TOL <= angulo <= maximo + TOL:

            errores.append(
                f"{nombre}: {angulo:.3f} fuera de "
                f"[{minimo}, {maximo}]"
            )

    return errores


def distancia_articular(q, q_actual):

    return math.sqrt(
        sum(
            (a - b)**2
            for a, b in zip(q[:4], q_actual[:4])
        )
    )


# ============================================================
# 4. CINEMATICA DIRECTA
# ============================================================

def proyeccion_herramienta(phi, ventosa):
    axial, radial = (VENTOSA_AXIAL_MM, VENTOSA_RADIAL_MM) if ventosa else (L4, 0.0)
    seno, coseno = math.sin(phi), math.cos(phi)
    return axial * seno + radial * coseno, axial * coseno - radial * seno


def cinematica_directa(q, *, ventosa=False):
    """Devuelve posición en baseFija_link en mm e inclinación de la muñeca en grados."""
    t1, t2, t3, t4 = map(math.radians, q[:4])
    phi = t2 + t3 + t4
    r_tcp, z_tcp = proyeccion_herramienta(phi, ventosa)
    r = L2 * math.sin(t2) + L3 * math.sin(t2 + t3) + r_tcp
    x = BASE_X + r * math.cos(t1)
    y = r * math.sin(t1)
    z = L1 + L2 * math.cos(t2) + L3 * math.cos(t2 + t3) + z_tcp

    return x, y, z, math.degrees(phi)


# ============================================================
# 5. CINEMATICA INVERSA
# ============================================================

def cinematica_inversa(x, y, z, phi_deg, q_actual, *, solo_geometria=False, ventosa=False):
    """Resuelve la posición de tool o suction_tcp en baseFija_link.

    En solo_geometria, la mejor solución puede exceder los límites articulares.
    Su campo valida sigue indicando si cumple los límites para el control.
    """

    if not all(math.isfinite(v) for v in [x, y, z, phi_deg]):
        raise ValueError("Pose cartesiana no valida.")

    if len(q_actual) != 5 or not all(math.isfinite(q) for q in q_actual):
        raise ValueError("Configuracion actual no valida.")

    if not solo_geometria and verificar_limites(q_actual):
        raise ValueError("Configuracion actual no valida.")

    phi = math.radians(phi_deg)

    soluciones = []

    # --------------------------------------------------------
    # Distancia radial del TCP
    # --------------------------------------------------------

    x_eje = x - BASE_X
    r1 = math.hypot(x_eje, y)

    # --------------------------------------------------------
    # Configuraciones posibles de la base
    # --------------------------------------------------------

    if r1 < TOL:

        bases = [
            (math.radians(q_actual[0]), 0.0)
        ]

    else:

        t1 = math.atan2(y, x_eje)

        bases = [
            (t1, r1),
            (t1 + math.pi, -r1)
        ]

    # --------------------------------------------------------
    # Evaluacion de las configuraciones
    # --------------------------------------------------------

    for t1, radio in bases:

        # Proyecciones del ultimo eslabon

        a1, b1 = proyeccion_herramienta(phi, ventosa)

        # Centro de la muneca respecto al hombro

        a2 = radio - a1
        b2 = z - L1 - b1

        r2 = math.hypot(a2, b2)

        # ----------------------------------------------------
        # Calculo de theta3 mediante la ley de cosenos
        # ----------------------------------------------------

        C3 = (
            r2**2 - L2**2 - L3**2
        ) / (2.0 * L2 * L3)

        # Verificar alcance geometrico

        if C3 < -1.0 - TOL or C3 > 1.0 + TOL:
            continue

        # Evitar errores numericos

        C3 = max(-1.0, min(1.0, C3))

        S3 = math.sqrt(max(0.0, 1.0 - C3**2))

        signos = [1, -1] if S3 > TOL else [1]

        # ----------------------------------------------------
        # Evaluar las dos soluciones de codo
        # ----------------------------------------------------

        for signo in signos:

            # Articulacion 3: Codo

            t3 = math.atan2(signo * S3, C3)

            # Articulacion 2: Hombro

            beta = math.atan2(a2, b2)

            alfa = math.atan2(
                L3 * math.sin(t3),
                L2 + L3 * math.cos(t3)
            )

            t2 = beta - alfa

            # Articulacion 4: Muneca

            t4 = phi - t2 - t3

            # Conversion a grados

            q = [
                normalizar(math.degrees(t1)),
                normalizar(math.degrees(t2)),
                normalizar(math.degrees(t3)),
                normalizar(math.degrees(t4)),
                q_actual[4]
            ]

            # Identificar configuracion del codo

            if S3 <= TOL:

                tipo = "Codo singular"

            elif signo > 0:

                tipo = "Codo positivo"

            else:

                tipo = "Codo negativo"

            # ------------------------------------------------
            # Verificacion de limites articulares
            # ------------------------------------------------

            errores = verificar_limites(q)

            # ------------------------------------------------
            # Validacion mediante cinematica directa
            # ------------------------------------------------

            xc, yc, zc, phic = cinematica_directa(q, ventosa=ventosa)

            error_pos = math.sqrt(
                (xc - x)**2
                + (yc - y)**2
                + (zc - z)**2
            )

            error_phi = abs(
                normalizar(phic - phi_deg)
            )

            if error_pos > 1e-6:
                errores.append("Error cartesiano excesivo.")

            if error_phi > 1e-6:
                errores.append("Error de orientacion excesivo.")

            soluciones.append({
                "tipo": tipo,
                "q": q,
                "valida": not errores,
                "errores": errores,
                "error_pos": error_pos,
                "error_phi": error_phi,
                "distancia": distancia_articular(q, q_actual)
            })

    # --------------------------------------------------------
    # Seleccionar la solucion mas cercana a la posicion actual
    # --------------------------------------------------------

    if solo_geometria:
        candidatas = [
            s for s in soluciones
            if s["error_pos"] <= 1e-6 and s["error_phi"] <= 1e-6
        ]
    else:
        candidatas = [s for s in soluciones if s["valida"]]

    mejor = min(
        candidatas,
        key=lambda s: s["distancia"],
        default=None
    )

    return soluciones, mejor


# ============================================================
# 6. MOSTRAR RESULTADOS
# ============================================================

def mostrar_resultados(soluciones, mejor):

    if not soluciones:

        print("\nPunto geometricamente inalcanzable.")
        return

    for i, s in enumerate(soluciones, start=1):

        print("\n" + "=" * 55)

        print(f"SOLUCION {i}: {s['tipo']}")

        for nombre, angulo in zip(NOMBRES, s["q"]):

            print(f"{nombre:10s}: {angulo:9.3f} grados")

        print(
            f"Error cartesiano: {s['error_pos']:.8f} mm"
        )

        print(
            f"Error orientacion: {s['error_phi']:.8f} grados"
        )

        print(
            f"Distancia articular: {s['distancia']:.3f} grados"
        )

        if s["valida"]:

            print("Estado: VALIDA")

        else:

            print("Estado: NO VALIDA")

            for error in s["errores"]:
                print(" -", error)

    print("\n" + "=" * 55)

    if mejor is None:

        print("No existen soluciones dentro de los limites.")

    else:

        print("SOLUCION SELECCIONADA")
        print("Configuracion:", mejor["tipo"])

        for nombre, angulo in zip(NOMBRES, mejor["q"]):

            print(f"{nombre:10s}: {angulo:9.3f} grados")

        x, y, z, phi = cinematica_directa(mejor["q"])

        print("\nVerificacion cartesiana:")

        print(f"X   = {x:.3f} mm")
        print(f"Y   = {y:.3f} mm")
        print(f"Z   = {z:.3f} mm")
        print(f"Phi = {phi:.3f} grados")


# ============================================================
# 7. PRUEBAS AUTOMATICAS
# ============================================================

def pruebas_automaticas():

    configuraciones = [
        [0,    0,   0,   0, 0],
        [0,   10,  20,   0, 0],
        [30,  20,  30, -10, 0],
        [-30, -20, 40,  10, 0],
        [45,  20, -10,  30, 0],
        [-45, -30, -20, 10, 0]
    ]

    q_actual = [0, 0, 0, 0, 0]

    for i, q in enumerate(configuraciones, start=1):

        print("\n" + "#" * 55)

        print(f"PRUEBA {i}")

        print("Configuracion de referencia:", q)

        x, y, z, phi = cinematica_directa(q)

        print(f"X   = {x:.3f} mm")
        print(f"Y   = {y:.3f} mm")
        print(f"Z   = {z:.3f} mm")
        print(f"Phi = {phi:.3f} grados")

        soluciones, mejor = cinematica_inversa(
            x, y, z, phi, q_actual
        )

        mostrar_resultados(soluciones, mejor)

    # Prueba de un punto inalcanzable

    print("\n" + "#" * 55)

    print("PRUEBA 7: PUNTO INALCANZABLE")

    soluciones, mejor = cinematica_inversa(
        500, 0, 500, 0, q_actual
    )

    mostrar_resultados(soluciones, mejor)


# ============================================================
# 8. MODO MANUAL
# ============================================================

def modo_manual():

    print("\nConfiguracion articular actual [grados]")

    q_actual = [
        float(input(f"{nombre}: "))
        for nombre in NOMBRES
    ]

    errores = verificar_limites(q_actual)

    if errores:

        print("\nConfiguracion actual no valida:")

        for error in errores:
            print(" -", error)

        return

    while True:

        print("\nIngrese la pose deseada del TCP")

        try:

            x = float(input("X [mm]: "))
            y = float(input("Y [mm]: "))
            z = float(input("Z [mm]: "))
            phi = float(input("Phi [grados]: "))

            soluciones, mejor = cinematica_inversa(
                x, y, z, phi, q_actual
            )

            mostrar_resultados(soluciones, mejor)

        except ValueError as error:

            print("Entrada no valida:", error)

        continuar = input(
            "\nEvaluar otra posicion? [S/N]: "
        )

        if continuar.upper() != "S":
            break


# ============================================================
# 9. PROGRAMA PRINCIPAL
# ============================================================

def main():

    print("=" * 55)
    print("PHANTOMX PINCHER - CINEMATICA INVERSA")
    print("=" * 55)

    print("\nDimensiones geometricas:")

    print(f"L1 = {L1:.2f} mm")
    print(f"L2 = {L2:.2f} mm")
    print(f"L3 = {L3:.2f} mm")
    print(f"L4 = {L4:.2f} mm")

    while True:

        print("\nMENU PRINCIPAL")

        print("1. Cinematica inversa manual")
        print("2. Pruebas automaticas")
        print("3. Salir")

        opcion = input("\nSeleccione una opcion: ")

        try:

            if opcion == "1":

                modo_manual()

            elif opcion == "2":

                pruebas_automaticas()

            elif opcion == "3":

                break

            else:

                print("Opcion no valida.")

        except ValueError as error:

            print("Error:", error)


if __name__ == "__main__":

    main()