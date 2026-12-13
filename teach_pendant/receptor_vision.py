#!/usr/bin/env python3

import os
import json

os.environ["ROS_DOMAIN_ID"] = "42"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class ReceptorVision(Node):

    def __init__(self):

        super().__init__("receptor_vision")

        self.piezas = []
        self.marco = ""
        self.estado = "esperando"

        self.subscription = self.create_subscription(
            String,
            "/pincher/vision/piezas",
            self.recibir_detecciones,
            1
        )

        self.timer = self.create_timer(
            0.5,
            self.mostrar_detecciones
        )

        self.get_logger().info(
            "Receptor de vision iniciado."
        )

    def recibir_detecciones(self, msg):

        try:

            datos = json.loads(msg.data)

            self.estado = datos.get(
                "estado", "desconocido"
            )

            self.marco = datos.get(
                "marco_xy", "desconocido"
            )

            self.piezas = datos.get("piezas", [])

        except (ValueError, TypeError, AttributeError) as e:

            self.piezas = []
            self.estado = "mensaje invalido"

            self.get_logger().error(str(e))

    def mostrar_detecciones(self):

        print("\033[2J\033[H", end="")

        print("=" * 76)
        print("       PHANTOM X100 - SISTEMA DE VISION ARTIFICIAL")
        print("=" * 76)

        print(f"Estado:          {self.estado}")
        print(f"Marco:           {self.marco}")
        print(f"Piezas recibidas: {len(self.piezas)}")

        print("-" * 76)

        print(
            f"{'ID':<5}"
            f"{'PIEZA':<12}"
            f"{'X [mm]':>10}"
            f"{'Y [mm]':>10}"
            f"{'SIMILITUD':>12}"
            f"{'POSTURA':>15}"
        )

        print("-" * 76)

        for i, pieza in enumerate(self.piezas, start=1):

            clase = pieza.get("clase", "?")
            postura = pieza.get("postura", "?")
            similitud = pieza.get("similitud", 0)

            xy = pieza.get("xy_mm")

            if not isinstance(xy, list) or len(xy) != 2:
                continue

            x, y = xy

            print(
                f"{i:<5}"
                f"{clase:<12}"
                f"{x:>10.2f}"
                f"{y:>10.2f}"
                f"{similitud * 100:>11.1f}%"
                f"{postura:>15}"
            )

        print("-" * 76)
        print("MODO MONITOREO - SIN MOVIMIENTO")
        print("Presione Ctrl+C para salir.")


def main():

    rclpy.init()

    nodo = ReceptorVision()

    try:

        rclpy.spin(nodo)

    except KeyboardInterrupt:

        pass

    finally:

        nodo.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":

    main()