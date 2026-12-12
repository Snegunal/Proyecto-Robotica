# ============================================================
# LABORATORIO DE ROBOTICA
# Actividad 12 - Control mediante cinematica inversa
# PhantomX Pincher X100
# ROS 2 Lyrical
# ============================================================

import math
import time
import csv
import os

from datetime import datetime

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState

from cinematica_inversa import (
    cinematica_directa,
    cinematica_inversa,
    verificar_limites,
    mostrar_resultados
)


# ============================================================
# 1. CONFIGURACION GENERAL
# ============================================================

TOPIC_COMMAND = "/pincher/command"
TOPIC_STATE = "/pincher/joint_states_raw"

JOINT_NAMES = [
    "waist",
    "shoulder",
    "elbow",
    "wrist",
    "gripper"
]

NOMBRES = [
    "Base",
    "Hombro",
    "Codo",
    "Muneca",
    "Pinza"
]

# Parametros del movimiento

TIEMPO_MOVIMIENTO = 5.0
FRECUENCIA = 10.0

TOLERANCIA_ARTICULAR = 1.0       # grados
TIMEOUT_LECTURA = 3.0           # segundos
TIMEOUT_MOVIMIENTO = 10.0       # segundos
ERROR_SEGUIMIENTO_MAX = 5.0     # grados

# Limitar desplazamientos durante las primeras pruebas.
# Aumentar solamente despues de validar el modelo fisico.

MAX_DESPLAZAMIENTO = 50.0       # grados

# Conversion entre el modelo geometrico y ROS 2.
# Debe verificarse experimentalmente.

SIGNOS_MODELO = [1, 1, 1, 1, 1]
OFFSET_MODELO = [0, 0, 0, 0, 0]

# Archivo de resultados

ARCHIVO_CSV = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "resultados_actividad_12.csv"
)


# ============================================================
# 2. NODO DE ROS 2
# ============================================================

class Actividad12(Node):

    def __init__(self):

        super().__init__("actividad_12")

        self.publisher = self.create_publisher(
            JointState,
            TOPIC_COMMAND,
            10
        )

        self.subscription = self.create_subscription(
            JointState,
            TOPIC_STATE,
            self.callback_estado,
            10
        )

        self.q_actual = None
        self.ultima_lectura = 0.0

        self.get_logger().info(
            "Nodo de cinematica inversa iniciado."
        )


    # ========================================================
    # 3. LECTURA DE POSICIONES ARTICULARES
    # ========================================================

    def callback_estado(self, msg):

        posiciones = dict(
            zip(msg.name, msg.position)
        )

        if not all(
            nombre in posiciones
            for nombre in JOINT_NAMES
        ):
            return

        q_ros = [
            math.degrees(posiciones[nombre])
            for nombre in JOINT_NAMES
        ]

        if not all(math.isfinite(q) for q in q_ros):
            return

        # Transformar de ROS al modelo geometrico

        self.q_actual = [
            signo * q + offset

            for q, signo, offset in zip(
                q_ros,
                SIGNOS_MODELO,
                OFFSET_MODELO
            )
        ]

        self.ultima_lectura = time.monotonic()


    def leer_posicion(self, timeout=TIMEOUT_LECTURA):

        inicio = time.monotonic()

        while rclpy.ok():

            rclpy.spin_once(
                self,
                timeout_sec=0.1
            )

            if (
                self.q_actual is not None
                and self.ultima_lectura >= inicio
            ):

                return self.q_actual.copy()

            if time.monotonic() - inicio > timeout:

                raise RuntimeError(
                    "No se reciben estados articulares."
                )

        raise RuntimeError("ROS 2 no esta disponible.")


    # ========================================================
    # 4. ENVIO DE COMANDOS ARTICULARES
    # ========================================================

    def enviar_posicion(self, q):

        errores = verificar_limites(q)

        if errores:

            raise RuntimeError(
                "Comando fuera de limites: "
                + "; ".join(errores)
            )

        if self.publisher.get_subscription_count() == 0:

            raise RuntimeError(
                "No hay controlador suscrito al comando."
            )

        # Transformar del modelo geometrico a ROS

        q_ros = [
            (angulo - offset) / signo

            for angulo, signo, offset in zip(
                q,
                SIGNOS_MODELO,
                OFFSET_MODELO
            )
        ]

        msg = JointState()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        # Enviar solamente las cuatro articulaciones
        # del manipulador. No modificar la pinza.

        msg.name = JOINT_NAMES[:4]

        msg.position = [
            math.radians(angulo)
            for angulo in q_ros[:4]
        ]

        self.publisher.publish(msg)


    # ========================================================
    # 5. INTERPOLACION ARTICULAR
    # ========================================================

    def movimiento_interpolado(
        self,
        q_inicial,
        q_final,
        duracion=TIEMPO_MOVIMIENTO
    ):

        pasos = max(
            1,
            int(duracion * FRECUENCIA)
        )

        periodo = duracion / pasos

        desplazamiento = max(
            abs(b - a)
            for a, b in zip(
                q_inicial[:4],
                q_final[:4]
            )
        )

        if desplazamiento > MAX_DESPLAZAMIENTO:

            raise RuntimeError(
                f"Desplazamiento de {desplazamiento:.2f} grados "
                f"supera el maximo de prueba de "
                f"{MAX_DESPLAZAMIENTO:.2f} grados."
            )

        # Verificacion previa de todos los puntos

        trayectoria = []

        for k in range(pasos + 1):

            tau = k / pasos

            # Polinomio de quinto orden

            h = (
                10 * tau**3
                - 15 * tau**4
                + 6 * tau**5
            )

            q = [

                qi + h * (qf - qi)

                for qi, qf in zip(
                    q_inicial,
                    q_final
                )
            ]

            errores = verificar_limites(q)

            if errores:

                raise RuntimeError(
                    "Trayectoria fuera de limites."
                )

            trayectoria.append(q)

        print("\nEjecutando movimiento interpolado...")

        inicio = time.monotonic()

        for k, q in enumerate(trayectoria):

            if not rclpy.ok():

                raise RuntimeError(
                    "Movimiento interrumpido."
                )

            # Actualizar retroalimentacion

            q_medida = self.leer_posicion(
                timeout=0.5
            )

            errores = verificar_limites(q_medida)

            if errores:

                raise RuntimeError(
                    "Posicion medida fuera de limites."
                )

            # Comparar con el ultimo punto enviado

            q_previa = trayectoria[max(0, k - 1)]

            error_seguimiento = max(
                abs(a - b)

                for a, b in zip(
                    q_medida[:4],
                    q_previa[:4]
                )
            )

            if error_seguimiento > ERROR_SEGUIMIENTO_MAX:

                raise RuntimeError(
                    "Error de seguimiento excesivo: "
                    f"{error_seguimiento:.2f} grados."
                )

            self.enviar_posicion(q)

            progreso = 100.0 * k / pasos

            print(
                f"\rProgreso: {progreso:6.1f} %",
                end="",
                flush=True
            )

            if k < pasos:

                siguiente = inicio + (k + 1) * periodo

                while (
                    rclpy.ok()
                    and time.monotonic() < siguiente
                ):

                    restante = siguiente - time.monotonic()

                    rclpy.spin_once(
                        self,
                        timeout_sec=max(
                            0.0,
                            min(0.02, restante)
                        )
                    )

        print("\nTrayectoria enviada correctamente.")


    # ========================================================
    # 6. VERIFICACION DEL MOVIMIENTO FINAL
    # ========================================================

    def esperar_posicion_final(self, q_final):

        inicio = time.monotonic()

        lecturas_correctas = 0

        q_medida = None

        while rclpy.ok():

            q_medida = self.leer_posicion(
                timeout=0.5
            )

            error_maximo = max(

                abs(a - b)

                for a, b in zip(
                    q_medida[:4],
                    q_final[:4]
                )
            )

            if error_maximo <= TOLERANCIA_ARTICULAR:

                lecturas_correctas += 1

            else:

                lecturas_correctas = 0

            # Confirmar varias lecturas consecutivas

            if lecturas_correctas >= 5:

                return q_medida, True

            if (
                time.monotonic() - inicio
                > TIMEOUT_MOVIMIENTO
            ):

                return q_medida, False

        raise RuntimeError("ROS 2 interrumpido.")


# ============================================================
# 7. FUNCIONES DE PRESENTACION
# ============================================================

def mostrar_articulaciones(q):

    for nombre, angulo in zip(NOMBRES, q):

        print(
            f"{nombre:10s}: {angulo:9.3f} grados"
        )


def mostrar_pose(pose):

    x, y, z, phi = pose

    print(f"X   = {x:9.3f} mm")
    print(f"Y   = {y:9.3f} mm")
    print(f"Z   = {z:9.3f} mm")
    print(f"Phi = {phi:9.3f} grados")


def normalizar(angulo):

    return (
        (angulo + 180.0) % 360.0
    ) - 180.0


# ============================================================
# 8. REGISTRO DE RESULTADOS EN CSV
# ============================================================

def guardar_resultados(
    pose_deseada,
    pose_estimada,
    q_deseada,
    q_medida,
    error_pos,
    error_phi,
    alcanzado
):

    archivo_nuevo = (
        not os.path.exists(ARCHIVO_CSV)
        or os.path.getsize(ARCHIVO_CSV) == 0
    )

    with open(
        ARCHIVO_CSV,
        "a",
        newline="",
        encoding="utf-8"
    ) as archivo:

        writer = csv.writer(archivo)

        if archivo_nuevo:

            writer.writerow([

                "Fecha",

                "X_d_mm",
                "Y_d_mm",
                "Z_d_mm",
                "Phi_d_deg",

                "X_estimado_mm",
                "Y_estimado_mm",
                "Z_estimado_mm",
                "Phi_estimado_deg",

                "Base_d_deg",
                "Hombro_d_deg",
                "Codo_d_deg",
                "Muneca_d_deg",
                "Pinza_d_deg",

                "Base_m_deg",
                "Hombro_m_deg",
                "Codo_m_deg",
                "Muneca_m_deg",
                "Pinza_m_deg",

                "Error_pos_mm",
                "Error_phi_deg",
                "Objetivo_alcanzado"
            ])

        writer.writerow([

            datetime.now().isoformat(
                timespec="seconds"
            ),

            *pose_deseada,
            *pose_estimada,

            *q_deseada,
            *q_medida,

            error_pos,
            error_phi,

            alcanzado
        ])

    print(
        "\nResultados guardados en:"
        f"\n{ARCHIVO_CSV}"
    )


# ============================================================
# 9. CONTROL MEDIANTE CINEMATICA INVERSA
# ============================================================

def control_cartesiano(nodo, ejecutar=False):

    # Leer posicion actual

    q_actual = nodo.leer_posicion()

    errores = verificar_limites(q_actual)

    if errores:

        print("\nConfiguracion actual fuera de limites:")

        for error in errores:

            print(" -", error)

        return

    print("\n" + "=" * 60)
    print("CONFIGURACION ARTICULAR ACTUAL")
    print("=" * 60)

    mostrar_articulaciones(q_actual)

    pose_actual = cinematica_directa(q_actual)

    print("\nPOSE CARTESIANA ACTUAL ESTIMADA")

    mostrar_pose(pose_actual)

    # Solicitar posicion cartesiana deseada

    print("\nIngrese la pose cartesiana deseada:")

    x = float(input("X [mm]: "))
    y = float(input("Y [mm]: "))
    z = float(input("Z [mm]: "))
    phi = float(input("Phi [grados]: "))

    pose_deseada = (x, y, z, phi)

    # Calcular cinematica inversa

    soluciones, mejor = cinematica_inversa(
        x,
        y,
        z,
        phi,
        q_actual
    )

    mostrar_resultados(soluciones, mejor)

    if mejor is None:

        print("\nMovimiento rechazado.")

        return

    q_final = list(mejor["q"])

    # Mantener la posicion de la pinza

    q_final[4] = q_actual[4]

    print("\nDESPLAZAMIENTO ARTICULAR REQUERIDO")

    for nombre, qi, qf in zip(
        NOMBRES,
        q_actual,
        q_final
    ):

        print(
            f"{nombre:10s}: {qf - qi:+9.3f} grados"
        )

    # Modo de calculo sin movimiento

    if not ejecutar:

        print("\nModo de calculo.")
        print("No se enviaron comandos al robot.")

        return

    desplazamiento = max(
        abs(a - b)

        for a, b in zip(
            q_actual[:4],
            q_final[:4]
        )
    )

    if desplazamiento > MAX_DESPLAZAMIENTO:

        print(
            "\nMovimiento rechazado por limite "
            "de desplazamiento de prueba."
        )

        print(
            f"Maximo permitido: "
            f"{MAX_DESPLAZAMIENTO:.1f} grados"
        )

        return

    # Confirmacion del usuario

    print("\nCompruebe que la trayectoria este libre.")
    print("No utilice los sliders durante el movimiento.")

    confirmacion = input(
        "\nEjecutar movimiento? [S/N]: "
    ).strip().upper()

    if confirmacion != "S":

        print("Movimiento cancelado.")

        return

    # Comprobar que el robot no se haya movido
    # mientras el usuario introducia los datos

    q_inicio = nodo.leer_posicion()

    cambio = max(
        abs(a - b)
        for a, b in zip(q_inicio, q_actual)
    )

    if cambio > TOLERANCIA_ARTICULAR:

        print(
            "\nLa configuracion inicial ha cambiado."
            "\nVuelva a calcular la cinematica inversa."
        )

        return

    q_final[4] = q_inicio[4]

    # Ejecutar movimiento

    nodo.movimiento_interpolado(
        q_inicio,
        q_final
    )

    # Leer posicion final

    q_medida, alcanzado = (
        nodo.esperar_posicion_final(q_final)
    )

    pose_estimada = cinematica_directa(q_medida)

    # ========================================================
    # Calcular errores
    # ========================================================

    error_pos = math.sqrt(

        sum(
            (d - m)**2

            for d, m in zip(
                pose_deseada[:3],
                pose_estimada[:3]
            )
        )
    )

    error_phi = abs(

        normalizar(
            pose_deseada[3] - pose_estimada[3]
        )
    )

    # ========================================================
    # Mostrar resultados finales
    # ========================================================

    print("\n" + "=" * 60)
    print("RESULTADOS DEL MOVIMIENTO")
    print("=" * 60)

    print("\nConfiguracion deseada:")

    mostrar_articulaciones(q_final)

    print("\nConfiguracion medida:")

    mostrar_articulaciones(q_medida)

    print("\nErrores articulares:")

    for nombre, qd, qm in zip(
        NOMBRES,
        q_final,
        q_medida
    ):

        print(
            f"{nombre:10s}: "
            f"{abs(qd - qm):9.3f} grados"
        )

    print("\nPose cartesiana deseada:")

    mostrar_pose(pose_deseada)

    print("\nPose cartesiana estimada:")

    mostrar_pose(pose_estimada)

    print(
        f"\nError cartesiano: {error_pos:.4f} mm"
    )

    print(
        f"Error de orientacion: {error_phi:.4f} grados"
    )

    if alcanzado:

        print("\nOBJETIVO ARTICULAR ALCANZADO")

    else:

        print("\nOBJETIVO NO CONFIRMADO")
        print("Se agoto el tiempo de espera.")

    guardar_resultados(

        pose_deseada,
        pose_estimada,

        q_final,
        q_medida,

        error_pos,
        error_phi,

        alcanzado
    )

    if not alcanzado:

        raise RuntimeError(
            "Movimiento no confirmado. Revisar el robot."
        )


# ============================================================
# 10. PROGRAMA PRINCIPAL
# ============================================================

def main():

    rclpy.init()

    nodo = Actividad12()

    try:

        print("\nEsperando retroalimentacion articular...")

        nodo.leer_posicion()

        print("Comunicacion establecida.")

        while rclpy.ok():

            print("\n" + "=" * 60)

            print("ACTIVIDAD 12 - PHANTOMX PINCHER")

            print("=" * 60)

            print("1. Consultar posicion actual")
            print("2. Calcular cinematica inversa")
            print("3. Ejecutar movimiento cartesiano")
            print("4. Salir")

            opcion = input(
                "\nSeleccione una opcion: "
            ).strip()

            try:

                if opcion == "1":

                    q_actual = nodo.leer_posicion()

                    print("\nPOSICION ARTICULAR")

                    mostrar_articulaciones(q_actual)

                    print("\nPOSICION CARTESIANA ESTIMADA")

                    mostrar_pose(
                        cinematica_directa(q_actual)
                    )

                elif opcion == "2":

                    control_cartesiano(
                        nodo,
                        ejecutar=False
                    )

                elif opcion == "3":

                    control_cartesiano(
                        nodo,
                        ejecutar=True
                    )

                elif opcion == "4":

                    break

                else:

                    print("Opcion no valida.")

            except ValueError as error:

                print(f"\nError de entrada: {error}")

    except KeyboardInterrupt:

        print("\nPrograma interrumpido por el usuario.")

    except RuntimeError as error:

        print(f"\nERROR: {error}")
        print("Se suspendio el envio de comandos.")
        print("Compruebe el estado fisico del robot.")

    finally:

        nodo.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()

        print("\nNodo de cinematica inversa finalizado.")


if __name__ == "__main__":

    main()