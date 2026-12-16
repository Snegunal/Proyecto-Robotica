#!/usr/bin/env python3

# ============================================================
# PHANTOM X100 - CONTROL INTEGRAL
# Control articular y cartesiano con ventosa
# ROS 2 Lyrical
# ============================================================

import os

os.environ["ROS_DOMAIN_ID"] = "42"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import math
import time
import json
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from pathlib import Path
from concurrent.futures import ThreadPoolExecutor

import tkinter as tk
from tkinter import ttk, messagebox, simpledialog

import numpy as np
from scipy.optimize import least_squares
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation

import rclpy
from sensor_msgs.msg import JointState

from sensor_msgs.msg import Image
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from PIL import Image as PILImage, ImageTk

from std_srvs.srv import SetBool
from ament_index_python.packages import get_package_share_directory


# ============================================================
# CONFIGURACIÓN GENERAL
# ============================================================

COMMAND_TOPIC = "/pincher/command"
FEEDBACK_TOPIC = "/pincher/joint_states_raw"
VISUAL_TOPIC = "/joint_states"

TORQUE_SERVICE = "/pincher/torque_enable"

HARDWARE_NAMES = [
    "waist",
    "shoulder",
    "elbow",
    "wrist"
]

JOINT_LABELS = [
    "Base",
    "Hombro",
    "Codo",
    "Muñeca"
]

BASE_DIR = Path(__file__).resolve().parent

POSE_FILE = BASE_DIR / "poses_phantom.json"
CONFIG_FILE = BASE_DIR / "limites_phantom.json"

# Velocidad máxima articular.
MAX_SPEED_DEG = 15.0
MAX_SPEED = np.radians(MAX_SPEED_DEG)

# Tiempo mínimo para un movimiento.
MIN_DURATION = 1.5

# Periodo de actualización.
DT = 0.05

# Supervisión del robot físico.
FEEDBACK_TIMEOUT = 0.75

MAX_TRACKING_ERROR = np.radians(10.0)
FINAL_TRACKING_ERROR = np.radians(2.0)

# Tolerancias de cinemática inversa.
POSITION_TOL_VIRTUAL = 0.001
ORIENTATION_TOL_VIRTUAL = np.radians(1.0)

POSITION_TOL_REAL = 0.003
ORIENTATION_TOL_REAL = np.radians(3.0)

ORIENTATION_WEIGHT = 0.10

# Resolución de las trayectorias lineales.
LINEAR_STEP = 0.005
ANGULAR_STEP = np.radians(2.0)


# ============================================================
# CONFIGURACIÓN DEL HARDWARE
# ============================================================

class HardwareConfig:

    def __init__(self):

        self.verified = False

        self.signs = np.ones(4)
        self.offsets = np.zeros(4)

        # Valores provisionales utilizados anteriormente.
        # No habilitan el movimiento real por sí solos.

        self.limits_deg = np.array([
            [-150.0, 150.0],
            [-75.0,   30.0],
            [-85.0,   60.0],
            [-80.0,   90.0]
        ])

        self.home_deg = np.zeros(4)

        if CONFIG_FILE.exists():

            data = json.loads(
                CONFIG_FILE.read_text()
            )

            self.limits_deg = np.array(
                data["limits_deg"],
                dtype=float
            )

            self.signs = np.array(
                data["signs"],
                dtype=float
            )

            self.offsets = np.radians(
                data["offsets_deg"]
            )

            self.home_deg = np.array(
                data.get("home_deg", [0, 0, 0, 0]),
                dtype=float
            )

            self.verified = (
                data.get("verified") is True
            )

        if self.limits_deg.shape != (4, 2):
            raise ValueError("Matriz de límites incorrecta.")

        if self.signs.shape != (4,):
            raise ValueError("Vector de signos incorrecto.")

        if self.offsets.shape != (4,):
            raise ValueError("Vector de offsets incorrecto.")

        if self.home_deg.shape != (4,):
            raise ValueError("Vector Home incorrecto.")

        if not np.all(np.isin(self.signs, [-1, 1])):
            raise ValueError("Los signos deben ser 1 o -1.")

        if not np.all(np.isfinite(self.limits_deg)):
            raise ValueError("Límites no finitos.")

        if not np.all(np.isfinite(self.offsets)):
            raise ValueError("Offsets no finitos.")

        if not np.all(np.isfinite(self.home_deg)):
            raise ValueError("Home no finito.")

        self.lower = np.radians(
            self.limits_deg[:, 0]
        )

        self.upper = np.radians(
            self.limits_deg[:, 1]
        )

        if np.any(self.lower >= self.upper):
            raise ValueError("Límites articulares inválidos.")

        self.home = np.radians(self.home_deg)

    def real_to_model(self, q):

        return (
            self.signs * np.asarray(q)
            + self.offsets
        )

    def model_to_real(self, q):

        return (
            np.asarray(q) - self.offsets
        ) / self.signs

    def model_limits(self):

        a = self.real_to_model(self.lower)
        b = self.real_to_model(self.upper)

        return np.minimum(a, b), np.maximum(a, b)

    def valid_real(self, q):

        q = np.asarray(q)

        return (
            np.all(np.isfinite(q))
            and np.all(q >= self.lower)
            and np.all(q <= self.upper)
        )


# ============================================================
# FUNCIONES MATEMÁTICAS
# ============================================================

def vec(s):

    return np.array([
        float(x) for x in s.split()
    ])


def wrap(a):

    return np.arctan2(
        np.sin(a),
        np.cos(a)
    )


def transform(xyz, rpy):

    T = np.eye(4)

    T[:3, :3] = Rotation.from_euler(
        "xyz",
        rpy
    ).as_matrix()

    T[:3, 3] = xyz

    return T


def quintic(t):

    t = np.clip(t, 0.0, 1.0)

    return (
        10.0 * t**3
        - 15.0 * t**4
        + 6.0 * t**5
    )


# ============================================================
# MODELO CINEMÁTICO
# ============================================================

class Model:

    def __init__(self, xml, config):

        self.config = config

        root = ET.fromstring(xml)

        self.joints = {}

        for j in root.findall("joint"):

            origin = j.find("origin")
            axis = j.find("axis")

            xyz = (
                vec(origin.get("xyz", "0 0 0"))
                if origin is not None
                else np.zeros(3)
            )

            rpy = (
                vec(origin.get("rpy", "0 0 0"))
                if origin is not None
                else np.zeros(3)
            )

            child = j.find("child").get("link")

            self.joints[child] = {

                "name": j.get("name"),

                "type": j.get("type"),

                "parent": j.find("parent").get("link"),

                "T": transform(xyz, rpy),

                "axis": (
                    vec(axis.get("xyz", "1 0 0"))
                    if axis is not None
                    else np.array([1., 0., 0.])
                ),

                "mimic": j.find("mimic") is not None
            }

        links = [
            l.get("name")
            for l in root.findall("link")
        ]

        tips = [
            name for name in links
            if name.endswith("end_effector")
        ]

        if len(tips) != 1:

            raise RuntimeError(
                f"TCP ambiguo o inexistente: {tips}"
            )

        self.tip = tips[0]

        chain = []

        link = self.tip

        while link in self.joints:

            joint = self.joints[link]

            chain.append(joint)

            link = joint["parent"]

        chain.reverse()

        bases = [

            joint["parent"]

            for joint in chain

            if joint["parent"].endswith("base_link")
        ]

        self.base = bases[0] if bases else link

        start = next(
            (
                i for i, j in enumerate(chain)
                if j["parent"] == self.base
            ),
            0
        )

        self.chain = chain[start:]

        self.active = [

            j for j in self.chain

            if j["type"] in ("revolute", "continuous")

            and not j["mimic"]
        ]

        if len(self.active) != 4:

            raise RuntimeError(
                "Se esperaban cuatro articulaciones."
            )

        self.names = [
            j["name"] for j in self.active
        ]

        self.other = [

            j["name"]

            for j in self.joints.values()

            if j["type"] in (
                "revolute",
                "continuous",
                "prismatic"
            )

            and not j["mimic"]

            and j["name"] not in self.names
        ]

        print("\n====================================")
        print("MODELO PHANTOM X100 CARGADO")
        print("====================================")
        print("Base:", self.base)
        print("TCP:", self.tip)

        for hw, model in zip(
            HARDWARE_NAMES,
            self.names
        ):

            print(hw, "->", model)

        print("====================================\n")


    # ========================================================
    # CINEMÁTICA DIRECTA
    # ========================================================

    def fk(self, q):

        T = np.eye(4)

        values = dict(
            zip(self.names, q)
        )

        for j in self.chain:

            T = T @ j["T"]

            if j["name"] in values:

                A = np.eye(4)

                axis = (
                    j["axis"]
                    / np.linalg.norm(j["axis"])
                )

                A[:3, :3] = Rotation.from_rotvec(
                    axis * values[j["name"]]
                ).as_matrix()

                T = T @ A

        return T


    # ========================================================
    # POSICIÓN Y ORIENTACIÓN DEL TCP
    # ========================================================

    def pose(self, q):

        T = self.fk(q)

        p = T[:3, 3]

        azimuth = q[0]

        radial = np.array([
            math.cos(azimuth),
            math.sin(azimuth),
            0.0
        ])

        z_axis = T[:3, 2]

        phi = math.atan2(
            z_axis[2],
            np.dot(z_axis, radial)
        )

        return np.r_[p, phi]


    def display_pose(self, q):

        p = self.pose(q)

        return np.r_[
            p[:3] * 1000,
            np.degrees(p[3])
        ]


    # ========================================================
    # CINEMÁTICA INVERSA
    # ========================================================

    def ik(self, target, current, real=False):

        def residual(q):

            p = self.pose(q)

            return np.r_[

                p[:3] - target[:3],

                ORIENTATION_WEIGHT * wrap(
                    p[3] - target[3]
                )
            ]

        seeds = [
            current.copy(),
            np.zeros(4)
        ]

        azimuth = math.atan2(
            target[1],
            target[0]
        )

        for base in (
            current[0],
            azimuth,
            azimuth + math.pi
        ):

            for shoulder in (
                -1.0, -0.5, 0.5, 1.0
            ):

                for elbow in (
                    -1.2, -0.5, 0.5, 1.2
                ):

                    seeds.append(
                        np.array([
                            wrap(base),
                            shoulder,
                            elbow,
                            wrap(-shoulder - elbow)
                        ])
                    )

        lo, hi = self.config.model_limits()

        position_tol = (
            POSITION_TOL_REAL
            if real
            else POSITION_TOL_VIRTUAL
        )

        orientation_tol = (
            ORIENTATION_TOL_REAL
            if real
            else ORIENTATION_TOL_VIRTUAL
        )

        solutions = []

        best_error = float("inf")

        for seed in seeds:

            if real:

                seed = np.clip(
                    seed,
                    lo + 1e-8,
                    hi - 1e-8
                )

                result = least_squares(

                    residual,

                    seed,

                    bounds=(lo, hi),

                    max_nfev=100,

                    ftol=1e-9,

                    xtol=1e-9,

                    gtol=1e-9
                )

                q = result.x

            else:

                # Sin restricciones articulares
                # en el gemelo digital.

                result = least_squares(

                    residual,

                    seed,

                    max_nfev=100,

                    ftol=1e-9,

                    xtol=1e-9,

                    gtol=1e-9
                )

                q = current + wrap(
                    result.x - current
                )

            e = residual(q)

            ep = np.linalg.norm(e[:3])

            eo = abs(
                e[3] / ORIENTATION_WEIGHT
            )

            best_error = min(
                best_error,
                ep
            )

            if (
                ep < position_tol
                and eo < orientation_tol
            ):

                solutions.append(q)

                # En trayectorias cercanas se prioriza
                # la continuidad de la solución.

                if np.linalg.norm(
                    q - current
                ) < np.radians(8):

                    break

        if not solutions:

            print(
                "Mejor error cartesiano:",
                best_error * 1000,
                "mm"
            )

            return None

        return min(

            solutions,

            key=lambda q: np.linalg.norm(
                q - current
            )
        )


    # ========================================================
    # DIAGNÓSTICO DE SOLUCIÓN VIRTUAL
    # ========================================================

    def diagnose(self, target, current):

        q = self.ik(
            target,
            current,
            real=False
        )

        if q is None:

            print("No existe solución virtual encontrada.")

            return

        hw = self.config.model_to_real(q)

        print("\n=== SOLUCIÓN VIRTUAL ===")

        for i, name in enumerate(JOINT_LABELS):

            angle = np.degrees(hw[i])

            lo, hi = self.config.limits_deg[i]

            valid = lo <= angle <= hi

            print(
                f"{name}: {angle:.2f}° | "
                f"[{lo}, {hi}] | "
                f"{'OK' if valid else 'FUERA DE RANGO'}"
            )

        print("========================\n")


    # ========================================================
    # PLANIFICACIÓN LINEAL CARTESIANA
    # ========================================================

    def linear_path(self, q0, target, real=False):

        start = self.pose(q0)

        delta_p = (
            target[:3] - start[:3]
        )

        delta_phi = wrap(
            target[3] - start[3]
        )

        distance = np.linalg.norm(delta_p)

        n = max(
            1,
            int(np.ceil(distance / LINEAR_STEP)),
            int(np.ceil(
                abs(delta_phi) / ANGULAR_STEP
            ))
        )

        # Puntos intermedios de la trayectoria.

        path = [q0.copy()]

        current = q0.copy()

        for i in range(1, n + 1):

            s = i / n

            point = np.r_[

                start[:3] + s * delta_p,

                start[3] + s * delta_phi
            ]

            solution = self.ik(
                point,
                current,
                real=real
            )

            if solution is None:

                raise RuntimeError(
                    f"No se encontró solución "
                    f"en el punto {i}/{n} de LIN."
                )

            # Evitar cambios bruscos de rama cinemática
            # en una trayectoria lineal.

            if np.max(
                np.abs(solution - current)
            ) > np.radians(20):

                raise RuntimeError(
                    "Cambio brusco de rama cinemática "
                    f"en el punto {i}/{n}."
                )

            path.append(solution.copy())

            current = solution

        return np.array(path)


# ============================================================
# COMUNICACIÓN CON ROS 2
# ============================================================

class RobotInterface:

    def __init__(self, node, model, config):

        self.node = node
        self.model = model
        self.config = config

        self.real_q = None

        self.last_feedback = 0.0

        self.torque_enabled = False
        self.torque_future = None

        self.visual_pub = node.create_publisher(
            JointState,
            VISUAL_TOPIC,
            10
        )

        self.command_pub = node.create_publisher(
            JointState,
            COMMAND_TOPIC,
            10
        )

        self.feedback_sub = node.create_subscription(
            JointState,
            FEEDBACK_TOPIC,
            self.feedback_callback,
            10
        )

        self.torque_client = node.create_client(
            SetBool,
            TORQUE_SERVICE
        )


    def feedback_callback(self, msg):

        values = dict(
            zip(msg.name, msg.position)
        )

        if not all(
            name in values
            for name in HARDWARE_NAMES
        ):

            return

        q = np.array([
            values[name]
            for name in HARDWARE_NAMES
        ])

        if not np.all(np.isfinite(q)):

            return

        self.real_q = q

        self.last_feedback = time.monotonic()


    def connected(self):

        return (

            self.real_q is not None

            and time.monotonic()
            - self.last_feedback < FEEDBACK_TIMEOUT

            and self.node.count_subscribers(
                COMMAND_TOPIC
            ) == 1

            and self.node.count_publishers(
                COMMAND_TOPIC
            ) == 1

            and self.node.count_publishers(
                FEEDBACK_TOPIC
            ) == 1

            and self.node.count_publishers(
                VISUAL_TOPIC
            ) == 1

            and self.node.count_publishers(
                "/robot_description"
            ) == 1
        )


    def measured_model(self):

        return self.config.real_to_model(
            self.real_q.copy()
        )


    def publish_visual(self, q):

        msg = JointState()

        msg.header.stamp = (
            self.node.get_clock().now().to_msg()
        )

        msg.name = (
            self.model.names
            + self.model.other
        )

        msg.position = (
            np.asarray(q).tolist()
            + [0.0] * len(self.model.other)
        )

        self.visual_pub.publish(msg)


    def publish_real(self, q):

        if not self.config.verified:
            return False

        if not self.connected():
            return False

        if not self.torque_enabled:
            return False

        if self.torque_future is not None:
            return False

        if not self.config.valid_real(q):
            return False

        msg = JointState()

        msg.header.stamp = (
            self.node.get_clock().now().to_msg()
        )

        msg.name = HARDWARE_NAMES.copy()

        msg.position = np.asarray(q).tolist()

        self.command_pub.publish(msg)

        return True


    # ========================================================
    # SERVICIO DE TORQUE
    # ========================================================

    def request_torque(self, enabled, callback):

        if self.torque_future is not None:

            callback(
                False,
                "Solicitud de torque pendiente."
            )

            return

        if not self.torque_client.service_is_ready():

            callback(
                False,
                "Servicio de torque no disponible."
            )

            return

        if enabled and not self.config.verified:

            callback(
                False,
                "Configuración física no verificada."
            )

            return

        request = SetBool.Request()

        request.data = bool(enabled)

        self.torque_enabled = False

        future = self.torque_client.call_async(
            request
        )

        self.torque_future = future

        def completed(f):

            self.torque_future = None

            try:

                response = f.result()

                self.torque_enabled = (
                    response.success
                    and enabled
                    and self.connected()
                )

                callback(
                    response.success,
                    response.message
                )

            except Exception as exc:

                self.torque_enabled = False

                callback(
                    False,
                    str(exc)
                )

        future.add_done_callback(completed)


# ============================================================
# TRAYECTORIAS
# ============================================================

class Trajectory:

    def __init__(self, path, stops=None):
        self.path = np.asarray(path, dtype=float)
        if (self.path.ndim != 2 or len(self.path) < 2
                or self.path.shape[1] != 4
                or not np.all(np.isfinite(self.path))):
            raise RuntimeError("Trayectoria inválida.")
        if np.max(np.sum(np.abs(np.diff(self.path, axis=0)), axis=0)) < np.radians(0.1):
            raise RuntimeError("La trayectoria no contiene movimiento.")

        # Frenar al final de cada etapa, no en cada punto de LIN.
        cuts = sorted(set([0, len(self.path)-1] + list(stops or [])))
        if cuts[0] != 0 or cuts[-1] != len(self.path)-1:
            raise RuntimeError("Índices de etapas inválidos.")
        self.stages = []
        durations = []
        for first, last in zip(cuts[:-1], cuts[1:]):
            points = self.path[first:last+1]
            keep = np.r_[True, np.max(np.abs(np.diff(points, axis=0)), axis=1) > 1e-10]
            points = points[keep]
            if len(points) < 2:
                continue
            # Parametrización por recorrido articular máximo de cada intervalo.
            u = np.r_[0., np.cumsum(np.max(np.abs(np.diff(points, axis=0)), axis=1))]
            u /= u[-1]
            curve = PchipInterpolator(u, points, axis=0)
            # Cota conservadora de |dq/du|, usando los extremos
            # de la derivada cuadrática de cada tramo cúbico.
            peak = 0.0
            for i, h in enumerate(np.diff(u)):
                A, B, C = 3*curve.c[0,i], 2*curve.c[1,i], curve.c[2,i]
                peak = max(peak, float(np.max(np.abs(C))),
                           float(np.max(np.abs(A*h*h+B*h+C))))
                for j in range(4):
                    if abs(A[j]) > 1e-14:
                        v = -B[j]/(2*A[j])
                        if 0 < v < h:
                            peak = max(peak, abs(A[j]*v*v+B[j]*v+C[j]))
            # La derivada máxima de la ley quíntica normalizada es 1.875.
            duration = max(MIN_DURATION, 1.875 * peak / MAX_SPEED)
            self.stages.append(curve)
            durations.append(duration)
        if not self.stages:
            raise RuntimeError("La trayectoria no contiene movimiento.")
        self.durations = np.asarray(durations)
        self.times = np.r_[0., np.cumsum(self.durations)]
        self.duration = float(self.times[-1])
        self.start = time.monotonic()
        self.last_command = self.path[0].copy()
        print(f"Trayectoria continua: {len(self.stages)} etapas | {self.duration:.2f} s")

    def sample(self):
        elapsed = max(0., time.monotonic() - self.start)
        if elapsed >= self.duration:
            return self.path[-1].copy(), True, elapsed
        i = min(np.searchsorted(self.times, elapsed, side="right")-1,
                len(self.stages)-1)
        u = (elapsed-self.times[i])/self.durations[i]
        q = self.stages[i](quintic(u))
        return np.asarray(q), False, elapsed


# ============================================================
# INTERFAZ GRÁFICA PRINCIPAL
# ============================================================

class App:

    def __init__(
        self,
        root,
        node,
        model,
        robot,
        config
    ):

        self.root = root
        self.node = node
        self.model = model
        self.robot = robot
        self.config = config

        self.q = np.zeros(4)

        self.real_mode = False

        self.trajectory = None

        self.updating = False

        self.joint_vars = []
        self.cart_vars = []

        self.joint_scales = []

        self.worker = ThreadPoolExecutor(
            max_workers=1
        )

        self.future = None

        self.plan_mode = None

        self.preview = None

        self.closed = False

        root.title(
            "Phantom X100 | Control integral"
        )

        # INTERFAZ RESPONSIVA RASPBERRY
        ancho = min(1120, max(320, root.winfo_screenwidth() - 24))
        alto = min(760, max(240, root.winfo_screenheight() - 64))
        root.geometry(f"{ancho}x{alto}")
        root.minsize(min(640, ancho), min(420, alto))

        self.status = tk.StringVar(
            value="Simulación lista."
        )

        self.mode_text = tk.StringVar(
            value="MODO VIRTUAL"
        )

        self.connection = tk.StringVar()

        self.torque_status = tk.StringVar()

        self.actual = tk.StringVar()

        self.motion_type = tk.StringVar(
            value="PTP"
        )


        self.tabs = ttk.Notebook(root)
        self.tabs.pack(fill="both", expand=True)

        self.manual_tab = ttk.Frame(self.tabs)
        self.vision_tab = ttk.Frame(self.tabs)

        self.tabs.add(
            self.manual_tab,
            text="Control manual"
        )

        self.tabs.add(
            self.vision_tab,
            text="Visión artificial"
        )

        self.build_interface()

        self.build_vision()

        self.auto_tab = ttk.Frame(self.tabs)

        self.tabs.add(
            self.auto_tab,
            text="Operación automática"
        )

        self.build_auto()



        self.sync_all(self.q)

        self.tick()


    # ========================================================
    # CONSTRUIR INTERFAZ
    # ========================================================

    def build_interface(self):

        ttk.Label(

            self.manual_tab,

            text="PHANTOM X100 | CONTROL INTEGRAL",

            font=("Arial", 22, "bold")

        ).pack(pady=(15, 5))

        ttk.Label(

            self.manual_tab,

            text="Control articular y cartesiano - TCP ventosa",

            font=("Arial", 12)

        ).pack(pady=5)

        ttk.Label(

            self.manual_tab,

            textvariable=self.mode_text,

            font=("Arial", 15, "bold")

        ).pack(pady=10)

        # ----------------------------------------------------
        # BOTONES DE MODO
        # ----------------------------------------------------

        mode_frame = ttk.Frame(self.manual_tab)

        mode_frame.pack(pady=5)

        ttk.Button(

            mode_frame,

            text="Modo virtual",

            command=self.enable_virtual

        ).pack(side="left", padx=5)

        ttk.Button(

            mode_frame,

            text="Conectar robot real",

            command=self.enable_real

        ).pack(side="left", padx=5)

        ttk.Button(

            mode_frame,

            text="ACTIVAR TORQUE",

            command=lambda: self.set_torque(True)

        ).pack(side="left", padx=5)

        ttk.Button(

            mode_frame,

            text="DESACTIVAR TORQUE",

            command=lambda: self.set_torque(False)

        ).pack(side="left", padx=5)

        # ----------------------------------------------------
        # PANELES ARTICULAR Y CARTESIANO
        # ----------------------------------------------------

        panels = ttk.Frame(
            self.manual_tab,
            padding=15
        )

        panels.pack(fill="x")

        panels.columnconfigure(0, weight=1)
        panels.columnconfigure(1, weight=1)

        joint_frame = ttk.LabelFrame(

            panels,

            text="CONTROL ARTICULAR [grados]",

            padding=12
        )

        joint_frame.grid(

            row=0,

            column=0,

            sticky="nsew",

            padx=8
        )

        cart_frame = ttk.LabelFrame(

            panels,

            text="CONTROL CARTESIANO",

            padding=12
        )

        cart_frame.grid(

            row=0,

            column=1,

            sticky="nsew",

            padx=8
        )

        # Controles articulares.

        for i, name in enumerate(
            JOINT_LABELS
        ):

            var, scale = self.create_slider(

                joint_frame,

                i,

                name,

                -180,

                180,

                self.joint_changed
            )

            self.joint_vars.append(var)

            self.joint_scales.append(scale)

        # Controles cartesianos.

        cart_data = [

            ("X [mm]", -450, 450),

            ("Y [mm]", -450, 450),

            ("Z [mm]", -250, 550),

            ("Orientación [°]", -180, 180)
        ]

        for i, (name, lo, hi) in enumerate(
            cart_data
        ):

            var, _ = self.create_slider(

                cart_frame,

                i,

                name,

                lo,

                hi,

                self.cart_changed
            )

            self.cart_vars.append(var)

        joint_frame.columnconfigure(
            1,
            weight=1
        )

        cart_frame.columnconfigure(
            1,
            weight=1
        )

        ttk.Button(

            joint_frame,

            text="Mover articular",

            command=self.move_joint

        ).grid(

            row=5,

            column=0,

            columnspan=3,

            pady=10
        )

        # Selector PTP / LIN.

        type_frame = ttk.Frame(cart_frame)

        type_frame.grid(

            row=5,

            column=0,

            columnspan=3,

            pady=5
        )

        ttk.Radiobutton(

            type_frame,

            text="PTP",

            variable=self.motion_type,

            value="PTP",

            command=self.invalidate_preview

        ).pack(side="left", padx=5)

        ttk.Radiobutton(

            type_frame,

            text="LIN",

            variable=self.motion_type,

            value="LIN",

            command=self.invalidate_preview

        ).pack(side="left", padx=5)

        ttk.Button(

            cart_frame,

            text="Mover cartesiano",

            command=self.move_cartesian

        ).grid(

            row=6,

            column=0,

            columnspan=3,

            pady=8
        )

        # ----------------------------------------------------
        # ACCIONES GENERALES
        # ----------------------------------------------------

        actions = ttk.Frame(self.manual_tab)

        actions.pack(pady=10)

        ttk.Button(

            actions,

            text="Home",

            command=self.home

        ).pack(side="left", padx=5)

        ttk.Button(

            actions,

            text="Copiar posición actual",

            command=self.copy_actual

        ).pack(side="left", padx=5)

        ttk.Button(

            actions,

            text="Guardar pose",

            command=self.save_pose

        ).pack(side="left", padx=5)

        ttk.Button(

            actions,

            text="Cargar pose",

            command=self.load_pose

        ).pack(side="left", padx=5)

        ttk.Button(

            actions,

            text="EJECUTAR PLAN REAL",

            command=self.execute_preview

        ).pack(side="left", padx=5)

        ttk.Button(

            actions,

            text="DETENER ENVÍO",

            command=self.stop

        ).pack(side="left", padx=5)

        # ----------------------------------------------------
        # PANEL DE ESTADO
        # ----------------------------------------------------

        state = ttk.LabelFrame(

            self.manual_tab,

            text="ESTADO DEL ROBOT",

            padding=15
        )

        state.pack(

            fill="both",

            expand=True,

            padx=20,

            pady=10
        )

        ttk.Label(

            state,

            textvariable=self.connection

        ).pack(pady=4)

        ttk.Label(

            state,

            textvariable=self.torque_status,

            font=("Arial", 12, "bold")

        ).pack(pady=4)

        ttk.Label(

            state,

            textvariable=self.actual,

            font=("Arial", 12),

            wraplength=1000

        ).pack(pady=10)

        ttk.Label(

            state,

            textvariable=self.status,

            wraplength=1000

        ).pack(pady=10)


    # ========================================================
    # CREAR SLIDER
    # ========================================================


    def build_vision(self):

        self.bridge = CvBridge()

        self.frame_msg = None
        self.frame_time = 0.0
        self.detection_time = 0.0

        self.detections = {}
        self.photo = None

        self.vision_status = tk.StringVar(
            value="Esperando datos ROS 2"
        )

        self.camera_status = tk.StringVar(
            value="Cámara desconectada"
        )

        self.pieces_status = tk.StringVar(
            value="Piezas detectadas: 0"
        )

        self.frame_status = tk.StringVar(
            value="Marco: desconocido"
        )

        # ----------------------------------------------------
        # ENCABEZADO
        # ----------------------------------------------------

        ttk.Label(
            self.vision_tab,
            text="PHANTOM X100 | VISIÓN ARTIFICIAL",
            font=("Arial", 21, "bold")
        ).pack(pady=(15, 5))

        ttk.Label(
            self.vision_tab,
            text="Sistema de reconocimiento de accesorios PVC",
            font=("Arial", 12)
        ).pack(pady=4)

        ttk.Label(
            self.vision_tab,
            textvariable=self.vision_status,
            font=("Arial", 11, "bold")
        ).pack(pady=8)

        # ----------------------------------------------------
        # CONTENEDOR PRINCIPAL
        # ----------------------------------------------------

        body = ttk.Frame(
            self.vision_tab,
            padding=12
        )

        body.pack(
            fill="both",
            expand=True
        )

        body.columnconfigure(0, weight=3)
        body.columnconfigure(1, weight=2)

        body.rowconfigure(0, weight=1)

        # ----------------------------------------------------
        # PANEL DE CÁMARA
        # ----------------------------------------------------

        camera_panel = ttk.LabelFrame(
            body,
            text="CÁMARA EN TIEMPO REAL",
            padding=8
        )

        camera_panel.grid(
            row=0,
            column=0,
            sticky="nsew",
            padx=(0, 10)
        )

        ttk.Label(
            camera_panel,
            textvariable=self.camera_status
        ).pack(pady=5)

        self.camera_canvas = tk.Canvas(
            camera_panel,
            bg="#17212b",
            highlightthickness=0
        )

        self.camera_canvas.pack(
            fill="both",
            expand=True
        )

        # ----------------------------------------------------
        # PANEL DE DETECCIONES
        # ----------------------------------------------------

        side = ttk.LabelFrame(
            body,
            text="PIEZAS DETECTADAS",
            padding=10
        )

        side.grid(
            row=0,
            column=1,
            sticky="nsew"
        )

        ttk.Label(
            side,
            textvariable=self.pieces_status,
            font=("Arial", 13, "bold")
        ).pack(pady=10)

        columns = (
            "clase",
            "x",
            "y",
            "similitud",
            "postura"
        )

        self.vision_table = ttk.Treeview(
            side,
            columns=columns,
            show="headings",
            height=10
        )

        headings = (
            "Pieza",
            "X mm",
            "Y mm",
            "Sim. %",
            "Postura"
        )

        widths = (
            75,
            65,
            65,
            65,
            90
        )

        for col, title, width in zip(
            columns,
            headings,
            widths
        ):

            self.vision_table.heading(
                col,
                text=title
            )

            self.vision_table.column(
                col,
                width=width,
                minwidth=45,
                anchor="center"
            )

        self.vision_table.pack(
            fill="both",
            expand=True
        )

        # ----------------------------------------------------
        # INFORMACIÓN DEL SISTEMA
        # ----------------------------------------------------

        info = ttk.LabelFrame(
            side,
            text="INFORMACIÓN",
            padding=10
        )

        info.pack(
            fill="x",
            pady=10
        )

        ttk.Label(
            info,
            textvariable=self.frame_status
        ).pack(pady=5)

        ttk.Label(
            info,
            text="Coordenadas expresadas en milímetros."
        ).pack(pady=4)

        ttk.Label(
            info,
            text="Marco de referencia pendiente de validar.",
            wraplength=300
        ).pack(pady=4)

        ttk.Label(
            info,
            text="MODO MONITOREO",
            font=("Arial", 12, "bold")
        ).pack(pady=8)

        ttk.Label(
            info,
            text="La visión no envía comandos de movimiento.",
            wraplength=300
        ).pack(pady=5)

        # ----------------------------------------------------
        # SUSCRIPTORES ROS 2
        # ----------------------------------------------------

        self.image_sub = self.node.create_subscription(
            Image,
            "/image_raw",
            self.receive_image,
            qos_profile_sensor_data
        )

        self.vision_sub = self.node.create_subscription(
            String,
            "/pincher/vision/piezas",
            self.receive_vision,
            1
        )

        self.root.after(
            100,
            self.refresh_vision
        )


    # ========================================================
    # RECIBIR IMAGEN
    # ========================================================

    def receive_image(self, msg):

        self.frame_msg = msg

        self.frame_time = time.monotonic()


    # ========================================================
    # RECIBIR DETECCIONES
    # ========================================================

    def receive_vision(self, msg):

        try:

            data = json.loads(msg.data)

            if not isinstance(data, dict):

                raise ValueError(
                    "Mensaje JSON inválido"
                )

            if not isinstance(data.get("piezas"), list):

                raise ValueError(
                    "Lista de piezas inválida"
                )

            self.detections = data

            self.detection_time = time.monotonic()

        except (ValueError, TypeError):

            self.detections = {}

            self.detection_time = 0.0


    # ========================================================
    # ACTUALIZAR INTERFAZ DE VISIÓN
    # ========================================================

    def refresh_vision(self):

        if self.closed:
            return

        try:

            now = time.monotonic()

            camera_ok = (
                self.frame_msg is not None
                and now - self.frame_time < 2.0
            )

            detections_ok = (
                self.detection_time > 0
                and now - self.detection_time < 2.0
            )

            # ------------------------------------------------
            # ESTADO DE COMUNICACIÓN
            # ------------------------------------------------

            camera_text = (
                "EN DIRECTO"
                if camera_ok
                else "SIN IMAGEN RECIENTE"
            )

            detection_text = (
                "RECIBIDAS"
                if detections_ok
                else "SIN DATOS RECIENTES"
            )

            self.vision_status.set(
                f"Cámara: {camera_text} | "
                f"Detecciones: {detection_text}"
            )

            self.camera_status.set(camera_text)

            # Actualizar gráficos solo cuando
            # la pestaña de visión está abierta.

            if self.tabs.select() != str(self.vision_tab):
                return

            # ------------------------------------------------
            # MOSTRAR IMAGEN
            # ------------------------------------------------

            self.camera_canvas.delete("all")

            if camera_ok:

                rgb = self.bridge.imgmsg_to_cv2(
                    self.frame_msg,
                    desired_encoding="rgb8"
                )

                image = PILImage.fromarray(rgb)

                width = max(
                    1,
                    self.camera_canvas.winfo_width()
                )

                height = max(
                    1,
                    self.camera_canvas.winfo_height()
                )

                scale = min(
                    width / image.width,
                    height / image.height
                )

                image = image.resize(
                    (
                        max(1, int(image.width * scale)),
                        max(1, int(image.height * scale))
                    ),
                    PILImage.Resampling.BILINEAR
                )

                self.photo = ImageTk.PhotoImage(image)

                self.camera_canvas.create_image(
                    width // 2,
                    height // 2,
                    image=self.photo
                )

            else:

                self.camera_canvas.create_text(
                    20,
                    20,
                    anchor="nw",
                    fill="white",
                    text="Esperando imagen de la cámara..."
                )

            # ------------------------------------------------
            # ACTUALIZAR TABLA
            # ------------------------------------------------

            self.vision_table.delete(
                *self.vision_table.get_children()
            )

            pieces = []

            if (
                camera_ok
                and detections_ok
                and self.detections.get("estado") == "detecciones"
            ):

                pieces = self.detections.get(
                    "piezas",
                    []
                )

            self.pieces_status.set(
                f"Piezas detectadas: {len(pieces)}"
            )

            marco = (
                self.detections.get("marco_xy", "desconocido")
                if detections_ok
                else "sin datos"
            )

            self.frame_status.set(
                f"Marco: {marco}"
            )

            for piece in pieces:

                try:

                    x, y = piece["xy_mm"]

                    clase = piece["clase"]

                    similitud = (
                        float(piece["similitud"]) * 100
                    )

                    postura = piece.get(
                        "postura",
                        "desconocida"
                    )

                    self.vision_table.insert(
                        "",
                        "end",
                        values=(
                            clase,
                            f"{float(x):.2f}",
                            f"{float(y):.2f}",
                            f"{similitud:.1f}",
                            postura
                        )
                    )

                except (KeyError, ValueError, TypeError):

                    continue

        except Exception as exc:

            self.vision_status.set(
                f"Error de visualización: {exc}"
            )

        finally:

            if not self.closed:

                self.root.after(
                    100,
                    self.refresh_vision
                )



    def build_auto(self):

        self.auto_controller_status = tk.StringVar(
            value="Esperando controlador."
        )

        # Reservar primero el pie de control; nunca queda dentro del scroll.
        auto_wrap = max(220, min(900, self.root.winfo_screenwidth() - 70))
        footer = ttk.Frame(self.auto_tab, padding=(6, 2))
        footer.pack(side="bottom", fill="x")

        controller_label = ttk.Label(
            footer,
            textvariable=self.auto_controller_status,
            font=("Arial", 10, "bold"),
            foreground="#174E85",
            wraplength=auto_wrap
        )
        controller_label.pack(side="bottom", fill="x", pady=2)

        self.auto_target = None
        self.auto_future = None
        self.auto_path = None
        self.auto_running = False

        self.auto_photo = None

        self.auto_piece = tk.StringVar(value="union")

        self.auto_status = tk.StringVar(
            value="Esperando selección de pieza."
        )

        self.auto_position = tk.StringVar(
            value="X: --- mm | Y: --- mm"
        )

        self.auto_step = tk.StringVar(
            value="Sin trayectoria calculada"
        )

        self.vision_offset_file = BASE_DIR / "offset_vision.json"
        self.vision_offsets = {axis: tk.StringVar(value=value)
                               for axis, value in (("x", "0"), ("y", "-5"), ("z", "0"))}
        self.vision_offset_enabled = tk.BooleanVar(value=True)
        self.load_vision_offsets()

        self.auto_params = {
            "aproximacion": tk.DoubleVar(value=66.0),
            "recogida": tk.DoubleVar(value=51.0),
            "elevacion": tk.DoubleVar(value=90.0),
            "radio": tk.DoubleVar(value=160.0),
            "retirada": tk.DoubleVar(value=170.0),
            "phi_recogida": tk.DoubleVar(value=-90.0),
            "phi_retirada": tk.DoubleVar(value=-45.0)
        }

        ttk.Label(
            self.auto_tab,
            text="PHANTOM X100 | OPERACIÓN AUTOMÁTICA",
            font=("Arial", 15, "bold")
        ).pack(pady=(4, 2))

        body = ttk.Frame(
            self.auto_tab,
            padding=10
        )

        # Empaquetar el cuerpo al final, después de reservar el pie.
        body.columnconfigure(0, weight=1)
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)

        # ----------------------------------------------------
        # PANEL DE CÁMARA
        # ----------------------------------------------------

        camera = ttk.LabelFrame(
            body,
            text="CÁMARA EN DIRECTO",
            padding=8
        )

        camera.grid(
            row=0,
            column=0,
            sticky="nsew",
            padx=(0, 10)
        )

        self.auto_canvas = tk.Canvas(
            camera,
            width=260,
            height=180,
            bg="#17212b",
            highlightthickness=0
        )

        self.auto_canvas.pack(
            fill="both",
            expand=True
        )

        # ----------------------------------------------------
        # PANEL DE CONFIGURACIÓN
        # ----------------------------------------------------

        # Panel derecho desplazable, independiente de la cámara y los botones.
        panel_outer = ttk.Frame(body)
        panel_outer.grid(row=0, column=1, sticky="nsew")
        panel_outer.columnconfigure(0, weight=1)
        panel_outer.rowconfigure(0, weight=1)

        panel_canvas = tk.Canvas(panel_outer, width=380, height=190,
                                 highlightthickness=0)
        scroll = ttk.Scrollbar(panel_outer, orient="vertical",
                               command=panel_canvas.yview)
        panel_canvas.configure(yscrollcommand=scroll.set)
        panel_canvas.grid(row=0, column=0, sticky="nsew")
        scroll.grid(row=0, column=1, sticky="ns")

        panel = ttk.Frame(panel_canvas)
        panel_window = panel_canvas.create_window(
            (0, 0), window=panel, anchor="nw"
        )

        def sync_scrollregion(_event=None):
            panel_canvas.configure(scrollregion=panel_canvas.bbox("all"))

        def sync_panel_width(event):
            panel_canvas.itemconfigure(panel_window, width=event.width)
            sync_scrollregion()

        panel.bind("<Configure>", sync_scrollregion)
        panel_canvas.bind("<Configure>", sync_panel_width)
        # La barra lateral siempre funciona; no se captura la rueda sobre spinboxes.
        panel_canvas.bind("<Button-4>", lambda e: panel_canvas.yview_scroll(-1, "units"))
        panel_canvas.bind("<Button-5>", lambda e: panel_canvas.yview_scroll(1, "units"))

        seleccion = ttk.LabelFrame(
            panel,
            text="SELECCIÓN DE PIEZA",
            padding=10
        )

        seleccion.pack(
            fill="x",
            pady=(0, 8)
        )

        ttk.Combobox(
            seleccion,
            textvariable=self.auto_piece,
            values=("union", "tee", "codo"),
            state="readonly"
        ).pack(fill="x", pady=5)

        ttk.Button(
            seleccion,
            text="Capturar coordenadas",
            command=self.capture_auto_piece
        ).pack(fill="x", pady=5)

        ttk.Label(
            seleccion,
            textvariable=self.auto_position,
            font=("Arial", 11, "bold")
        ).pack(pady=6)

        offset_box = ttk.LabelFrame(seleccion, text="COMPENSACIÓN VISIÓN [mm]", padding=4)
        offset_box.pack(fill="x", pady=3)
        for col, axis in enumerate(("x", "y", "z")):
            ttk.Label(offset_box, text=axis.upper()).grid(row=0, column=2*col)
            ttk.Spinbox(offset_box, from_=-20, to=20, increment=1,
                        textvariable=self.vision_offsets[axis], width=6).grid(row=0, column=2*col+1, padx=3)
        ttk.Checkbutton(offset_box, text="Activar", variable=self.vision_offset_enabled).grid(row=1, column=0, columnspan=2, sticky="w")
        ttk.Button(offset_box, text="Cero", command=self.reset_vision_offsets).grid(row=1, column=2, columnspan=2)
        ttk.Button(offset_box, text="Guardar", command=self.save_vision_offsets).grid(row=1, column=4, columnspan=2)
        for var in (*self.vision_offsets.values(), self.vision_offset_enabled, self.auto_params["recogida"]):
            var.trace_add("write", self.vision_offset_changed)

        # ----------------------------------------------------
        # PARÁMETROS
        # ----------------------------------------------------

        parametros = ttk.LabelFrame(
            panel,
            text="CONFIGURACIÓN DE TRAYECTORIA",
            padding=10
        )

        parametros.pack(
            fill="x",
            pady=5
        )

        campos = (
            ("aproximacion", "Z aproximación [mm]"),
            ("recogida", "Z recogida [mm]"),
            ("elevacion", "Z elevación corta [mm]"),
            ("radio", "Radio retirada [mm]"),
            ("retirada", "Z retirada [mm]"),
            ("phi_recogida", "Inclinación recogida [°]"),
            ("phi_retirada", "Inclinación retirada [°]")
        )

        for i, (key, label) in enumerate(campos):

            ttk.Label(
                parametros,
                text=label
            ).grid(
                row=i,
                column=0,
                sticky="w",
                pady=1
            )

            ttk.Entry(
                parametros,
                textvariable=self.auto_params[key],
                width=9
            ).grid(
                row=i,
                column=1,
                padx=8,
                pady=1
            )

        # ----------------------------------------------------
        # TABLA DE TRAYECTORIA
        # ----------------------------------------------------

        tabla = ttk.LabelFrame(
            panel,
            text="SECUENCIA PROGRAMADA",
            padding=5
        )

        tabla.pack(
            fill="both",
            expand=True,
            pady=5
        )

        cols = ("etapa", "x", "y", "z", "phi", "tipo")

        self.auto_table = ttk.Treeview(
            tabla,
            columns=cols,
            show="headings",
            height=4
        )

        encabezados = (
            "Etapa", "X", "Y", "Z", "Phi", "Mov."
        )

        anchos = (95, 48, 48, 48, 48, 45)

        for col, titulo, ancho in zip(
            cols,
            encabezados,
            anchos
        ):

            self.auto_table.heading(
                col,
                text=titulo
            )

            self.auto_table.column(
                col,
                width=ancho,
                anchor="center"
            )

        self.auto_table.pack(
            fill="both",
            expand=True
        )

        # ----------------------------------------------------
        # BOTONES
        # ----------------------------------------------------

        # Botones fijos en dos filas, incluidos DETENER y HOME.
        buttons = ttk.Frame(footer)
        buttons.pack(fill="x")
        for column in range(3):
            buttons.columnconfigure(column, weight=1, uniform="auto")

        for column, (label, callback) in enumerate((
            ("CALCULAR TRAYECTORIA", self.calculate_auto),
            ("SIMULAR CICLO", self.simulate_auto),
            ("EJECUTAR REAL", self.execute_auto_real),
        )):
            ttk.Button(buttons, text=label, command=callback).grid(
                row=0, column=column, padx=2, pady=2, sticky="ew"
            )

        ttk.Button(buttons, text="DETENER", command=self.stop_auto).grid(
            row=1, column=0, columnspan=2, padx=2, pady=2, sticky="ew"
        )
        ttk.Button(buttons, text="HOME", command=self.auto_home).grid(
            row=1, column=2, padx=2, pady=2, sticky="ew"
        )

        # ----------------------------------------------------
        # ESTADO
        # ----------------------------------------------------

        ttk.Label(
            footer,
            textvariable=self.auto_status,
            font=("Arial", 10, "bold"),
            wraplength=auto_wrap
        ).pack(fill="x", pady=1)

        ttk.Label(
            footer,
            textvariable=self.auto_step,
            wraplength=auto_wrap
        ).pack(fill="x", pady=1)

        ttk.Label(
            panel,
            text="Recogida automática. Accionamiento de vacío pendiente.",
            wraplength=320
        ).pack(fill="x", pady=3)

        # Actualizar el ancho de los estados al redimensionar.
        auto_labels = [w for w in footer.winfo_children() if isinstance(w, ttk.Label)]
        def resize_status(event):
            wrap = max(180, event.width - 14)
            for label in auto_labels:
                label.configure(wraplength=wrap)

        footer.bind("<Configure>", resize_status)

        # El cuerpo utiliza únicamente el espacio restante; el pie queda visible.
        body.pack(fill="both", expand=True)

        self.root.after(
            100,
            self.refresh_auto
        )


    # ========================================================
    # DETECCIÓN VÁLIDA Y RECIENTE
    # ========================================================

    def read_vision_offsets(self, effective=True):
        values = tuple(float(self.vision_offsets[a].get()) for a in ("x", "y", "z"))
        if not all(math.isfinite(v) and abs(v) <= 20 for v in values):
            raise ValueError("Offsets fuera del rango ±20 mm.")
        return values if not effective or self.vision_offset_enabled.get() else (0., 0., 0.)

    def load_vision_offsets(self):
        if not self.vision_offset_file.exists():
            return
        try:
            data = json.loads(self.vision_offset_file.read_text(encoding="utf-8"))
            values = [float(data[a]) for a in ("x", "y", "z")]
            if not all(math.isfinite(v) and abs(v) <= 20 for v in values):
                raise ValueError("Offsets inválidos")
            if not isinstance(data["enabled"], bool):
                raise ValueError("Estado inválido")
            for a, v in zip(("x", "y", "z"), values):
                self.vision_offsets[a].set(str(v))
            self.vision_offset_enabled.set(data["enabled"])
        except (OSError, ValueError, TypeError, KeyError) as exc:
            print("No se cargaron offsets de visión:", exc)

    def save_vision_offsets(self):
        try:
            values = self.read_vision_offsets(effective=False)
            data = dict(zip(("x", "y", "z"), values))
            data["enabled"] = self.vision_offset_enabled.get()
            self.vision_offset_file.write_text(json.dumps(data, indent=2), encoding="utf-8")
            self.auto_status.set("Compensación guardada.")
        except Exception as exc:
            self.auto_status.set(str(exc))

    def reset_vision_offsets(self):
        for var in self.vision_offsets.values():
            var.set("0")

    def update_vision_offset_display(self):
        if self.auto_target is None:
            self.auto_position.set("Original / objetivo: sin captura")
            return
        _, x, y = self.auto_target
        try:
            dx, dy, dz = self.read_vision_offsets()
            z = float(self.auto_params["recogida"].get())
            if not math.isfinite(z):
                raise ValueError("Z inválida")
            self.auto_position.set(f"Visión: X={x:.2f} | Y={y:.2f} mm\n"
                                   f"Objetivo: X={x+dx:.2f} | Y={y+dy:.2f} | Z={z+dz:.2f} mm")
        except (ValueError, tk.TclError):
            self.auto_position.set("Compensación o altura inválida.")

    def vision_offset_changed(self, *_):
        self.update_vision_offset_display()
        # No cambiar una trayectoria que ya está en ejecución.
        if self.auto_running:
            return
        self.auto_path = None
        if hasattr(self, "auto_table"):
            self.auto_table.delete(*self.auto_table.get_children())
        self.auto_step.set("Compensación modificada. Recalcula la trayectoria.")

    def get_auto_detection(self):

        now = time.monotonic()

        if now - self.frame_time > 2.0:
            raise RuntimeError("No hay imagen reciente.")

        if now - self.detection_time > 2.0:
            raise RuntimeError("No hay detecciones recientes.")

        if self.detections.get("estado") != "detecciones":
            raise RuntimeError("No hay piezas detectadas.")

        if self.detections.get("marco_xy") != "baseFija_link":
            raise RuntimeError("Marco de visión inesperado.")

        clase = self.auto_piece.get()

        candidates = []

        for piece in self.detections.get("piezas", []):

            try:

                if piece.get("clase") != clase:
                    continue

                if piece.get("postura") != "acostada":
                    continue

                if piece.get("requiere_reorientacion", True):
                    continue

                x, y = map(float, piece["xy_mm"])

                score = float(piece["similitud"])

                if not np.all(np.isfinite([x, y, score])):
                    continue

                if score < 0.80:
                    continue

                candidates.append(
                    (score, x, y)
                )

            except (KeyError, TypeError, ValueError):

                continue

        if not candidates:

            raise RuntimeError(
                "No hay una pieza válida de tipo " + clase
            )

        score, x, y = max(
            candidates,
            key=lambda item: item[0]
        )

        return clase, x, y, score


    # ========================================================
    # CAPTURAR PIEZA
    # ========================================================

    def capture_auto_piece(self):

        if self.auto_running or self.auto_future is not None:
            return

        self.auto_target = None
        self.auto_path = None

        try:

            clase, x, y, score = self.get_auto_detection()

            self.auto_target = (
                clase, x, y
            )

            self.update_vision_offset_display()

            self.auto_status.set(
                f"{clase.upper()} capturada | "
                f"Similitud: {score * 100:.1f}%"
            )

            self.auto_step.set(
                "Lista para calcular trayectoria."
            )

        except Exception as exc:

            self.auto_position.set(
                "X: --- mm | Y: --- mm"
            )

            self.auto_status.set(str(exc))


    # ========================================================
    # GENERAR OBJETIVOS CARTESIANOS
    # ========================================================

    def make_auto_targets(self):

        if self.auto_target is None:

            raise RuntimeError(
                "Primero captura las coordenadas."
            )

        clase, x, y = self.auto_target

        if clase != self.auto_piece.get():

            raise RuntimeError(
                "Cambió la clase. Captura nuevamente."
            )

        p = {
            key: float(var.get())
            for key, var in self.auto_params.items()
        }

        if not np.all(np.isfinite(list(p.values()))):

            raise RuntimeError("Parámetros inválidos.")

        dx, dy, dz = self.read_vision_offsets()
        x += dx
        y += dy
        # Z compensa únicamente la altura de contacto; las alturas de seguridad se conservan.
        p["recogida"] += dz

        if not (
            p["recogida"] < p["aproximacion"]
            <= p["elevacion"] < p["retirada"]
        ):

            raise RuntimeError(
                "Comprueba el orden de las alturas."
            )

        if p["radio"] <= math.hypot(x, y):

            raise RuntimeError(
                "El radio de retirada debe superar "
                "el radio de la pieza."
            )

        theta = math.atan2(y, x)

        xr = p["radio"] * math.cos(theta)
        yr = p["radio"] * math.sin(theta)

        return [
            (
                "Aproximación",
                x, y,
                p["aproximacion"],
                p["phi_recogida"],
                "PTP"
            ),
            (
                "Recogida",
                x, y,
                p["recogida"],
                p["phi_recogida"],
                "LIN"
            ),
            (
                "Elevación",
                x, y,
                p["elevacion"],
                p["phi_recogida"],
                "LIN"
            ),
            (
                "Retirada",
                xr, yr,
                p["retirada"],
                p["phi_retirada"],
                "PTP"
            )
        ]


    # ========================================================
    # PLANIFICAR TODA LA SECUENCIA
    # ========================================================

    def calculate_auto(self):

        if self.real_mode:

            if not self.robot.connected():
                self.auto_status.set(
                    "Controlador físico no disponible."
                )
                return

        if self.busy():

            self.auto_status.set(
                "Hay otro movimiento o cálculo activo."
            )

            return

        if self.auto_running or self.auto_future is not None:
            return

        self.auto_path = None

        try:

            targets = self.make_auto_targets()

        except Exception as exc:

            self.auto_status.set(str(exc))

            return

        self.auto_table.delete(
            *self.auto_table.get_children()
        )

        for name, x, y, z, phi, motion in targets:

            self.auto_table.insert(
                "",
                "end",
                values=(
                    name,
                    f"{x:.1f}",
                    f"{y:.1f}",
                    f"{z:.1f}",
                    f"{phi:.0f}",
                    motion
                )
            )

        real = bool(self.real_mode)

        if real:
            q0 = self.robot.measured_model().copy()
        else:
            q0 = self.q.copy()

        self.auto_plan_real = real
        self.auto_start_q = q0.copy()

        self.auto_snapshot = tuple(targets)

        self.auto_status.set(
            "Calculando cinemática de las cuatro etapas..."
        )

        self.auto_step.set(
            "Planificación en curso"
        )

        def calculate():

            current = np.asarray(
                q0,
                dtype=float
            ).copy()

            complete = [current.copy()]
            stops = []

            print("\n===== PLANIFICACION AUTOMATICA =====")
            print("Modo real:", real)
            print("Objetivos:", len(targets))
            print(
                "Inicio articular:",
                np.degrees(current)
            )

            for name, x, y, z, phi, motion in targets:

                target = np.array([
                    float(x) / 1000.0,
                    float(y) / 1000.0,
                    float(z) / 1000.0,
                    np.radians(float(phi))
                ])

                print("\nETAPA:", name)
                print("Movimiento:", motion)
                print("Objetivo [mm, grados]:",
                      x, y, z, phi)

                try:

                    if motion == "PTP":

                        solution = self.model.ik(
                            target,
                            current.copy(),
                            real=real
                        )

                        if solution is None:
                            raise RuntimeError(
                                "Sin solucion cinematica."
                            )

                        segment = np.array([
                            current.copy(),
                            solution.copy()
                        ])

                    elif motion == "LIN":

                        segment = self.model.linear_path(
                            current.copy(),
                            target,
                            real=real
                        )

                    else:

                        raise RuntimeError(
                            "Movimiento desconocido."
                        )

                    segment = np.asarray(
                        segment,
                        dtype=float
                    )

                    if segment.ndim != 2:
                        raise RuntimeError(
                            "Dimensiones invalidas."
                        )

                    if len(segment) < 2:
                        raise RuntimeError(
                            "Segmento incompleto."
                        )

                    if segment.shape[1] != 4:
                        raise RuntimeError(
                            "Numero de articulaciones invalido."
                        )

                    if not np.all(np.isfinite(segment)):
                        raise RuntimeError(
                            "Valores articulares invalidos."
                        )

                    if not np.allclose(
                        segment[0],
                        current,
                        atol=1e-8,
                        rtol=0.0
                    ):
                        raise RuntimeError(
                            "Segmento discontinuo."
                        )

                    destination = segment[-1].copy()

                    achieved = self.model.pose(
                        destination
                    )

                    error_mm = np.linalg.norm(
                        achieved[:3] - target[:3]
                    ) * 1000.0

                    error_phi = abs(
                        np.degrees(
                            wrap(
                                achieved[3] - target[3]
                            )
                        )
                    )

                    print(
                        "TCP alcanzado:",
                        self.model.display_pose(
                            destination
                        )
                    )

                    print(
                        "Error cartesiano:",
                        round(error_mm, 4),
                        "mm"
                    )

                    print(
                        "Error angular:",
                        round(error_phi, 4),
                        "grados"
                    )

                    pos_tol = (
                        POSITION_TOL_REAL
                        if real
                        else POSITION_TOL_VIRTUAL
                    ) * 1000.0

                    ang_tol = np.degrees(
                        ORIENTATION_TOL_REAL
                        if real
                        else ORIENTATION_TOL_VIRTUAL
                    )

                    if error_mm > pos_tol:
                        raise RuntimeError(
                            "El TCP no alcanza el objetivo."
                        )

                    if error_phi > ang_tol:
                        raise RuntimeError(
                            "Orientacion incorrecta."
                        )

                    if real:

                        for q in segment:

                            hardware_q = (
                                self.config.model_to_real(q)
                            )

                            if not self.config.valid_real(
                                hardware_q
                            ):
                                raise RuntimeError(
                                    "Fuera de limites fisicos."
                                )

                    for q in segment[1:]:

                        if not np.allclose(
                            complete[-1],
                            q,
                            atol=1e-8,
                            rtol=0.0
                        ):

                            complete.append(q.copy())

                    stops.append(len(complete) - 1)
                    current = destination.copy()

                    print(
                        "Destino articular:",
                        np.round(
                            np.degrees(current),
                            3
                        )
                    )

                    print(
                        "Puntos acumulados:",
                        len(complete),
                        flush=True
                    )

                except Exception as exc:

                    raise RuntimeError(
                        f"{name}: {exc}"
                    ) from exc

            path = np.asarray(
                complete,
                dtype=float
            )

            if len(path) < 2:

                raise RuntimeError(
                    "La secuencia no contiene movimiento."
                )

            print("\n===== PLAN COMPLETO =====")
            print("Puntos totales:", len(path))
            print("Inicio:", np.degrees(path[0]))
            print("Final:", np.degrees(path[-1]))
            print("=========================",
                  flush=True)

            return path, stops

        self.auto_future = self.worker.submit(
            calculate
        )


    # ========================================================
    # RECIBIR RESULTADO DE PLANIFICACIÓN
    # ========================================================

    def check_auto_future(self):

        if self.auto_future is None:
            return

        if not self.auto_future.done():
            return

        future = self.auto_future

        self.auto_future = None

        try:

            path, self.auto_stops = future.result()
            if tuple(self.make_auto_targets()) != self.auto_snapshot:
                raise RuntimeError("Cambió la configuración durante el cálculo. Recalcula.")

            self.auto_path = path

            self.auto_status.set(
                f"Trayectoria calculada: {len(path)} "
                "puntos articulares."
            )

            self.auto_step.set(
                "Pulsa EJECUTAR REAL."
                if self.auto_plan_real
                else "Pulsa SIMULAR CICLO para visualizar."
            )

        except Exception as exc:

            self.auto_path = None

            self.auto_status.set(
                f"Error de planificación: {exc}"
            )

            self.auto_step.set(
                "No se generó un ciclo."
            )


    # ========================================================
    # SIMULAR CICLO COMPLETO
    # ========================================================

    def simulate_auto(self):

        if self.real_mode:

            self.auto_status.set(
                "Ciclo disponible únicamente en virtual."
            )

            return

        if self.busy() or self.auto_future is not None:

            self.auto_status.set(
                "Hay una operación activa."
            )

            return

        if self.auto_path is None:

            self.auto_status.set(
                "Primero calcula la trayectoria."
            )

            return

        if np.max(
            np.abs(self.q - self.auto_start_q)
        ) > np.radians(0.1):

            self.auto_path = None

            self.auto_status.set(
                "Cambió la pose inicial. Recalcula."
            )

            return

        try:

            if tuple(self.make_auto_targets()) != self.auto_snapshot:

                raise RuntimeError(
                    "Cambió la configuración. Recalcula."
                )

            clase, x, y, score = self.get_auto_detection()

            _, x0, y0 = self.auto_target

            if math.hypot(x - x0, y - y0) > 3.0:

                raise RuntimeError(
                    "La pieza cambió de posición. "
                    "Captura nuevamente y recalcula."
                )

        except Exception as exc:

            self.auto_status.set(str(exc))

            return

        self.preview = None

        self.auto_running = True

        self.auto_step.set(
            "Aproximación → Recogida → Elevación → Retirada"
        )

        self.auto_status.set(
            "Ejecutando ciclo virtual..."
        )

        self.trajectory = Trajectory(
            self.auto_path.copy(), self.auto_stops
        )


    # ========================================================
    # DETENER OPERACIÓN AUTOMÁTICA
    # ========================================================


    def execute_auto_real(self):

        if not self.real_mode:

            self.auto_status.set(
                "Selecciona Conectar robot real."
            )
            return

        if self.busy():
            return

        if not self.robot.connected():

            self.auto_status.set(
                "Controlador físico no disponible."
            )
            return

        if not self.robot.torque_enabled:

            self.auto_status.set(
                "Activa primero el torque."
            )
            return

        if self.auto_path is None:

            self.auto_status.set(
                "Primero calcula la trayectoria."
            )
            return

        if not getattr(self, "auto_plan_real", False):

            self.auto_status.set(
                "Recalcula la trayectoria en modo real."
            )
            return

        try:

            if tuple(self.make_auto_targets()) != self.auto_snapshot:

                raise RuntimeError(
                    "Cambió la configuración. Recalcula."
                )

            clase, x, y, score = self.get_auto_detection()

            _, x0, y0 = self.auto_target

            if math.hypot(x-x0, y-y0) > 3.0:

                raise RuntimeError(
                    "La pieza cambió de posición."
                )

            path = self.auto_path.copy()

            measured = self.robot.measured_model()

            if np.max(
                np.abs(measured - path[0])
            ) > np.radians(1.0):

                raise RuntimeError(
                    "Cambió la pose inicial. Recalcula."
                )

            path[0] = measured.copy()

            for q in path:

                hardware_q = self.config.model_to_real(q)

                if not self.config.valid_real(hardware_q):

                    raise RuntimeError(
                        "Trayectoria fuera de límites físicos."
                    )

            # Reutilizar el mecanismo físico original.
            self.preview = None

            self.prepare_path(
                path,
                "AUTO REAL", self.auto_stops
            )

            if self.preview is None:

                raise RuntimeError(
                    "No se pudo preparar el plan real."
                )

            self.execute_preview()

            if self.trajectory is not None:

                self.auto_running = True

                self.auto_step.set(
                    "Aproximación > Recogida > Elevación > Retirada"
                )

                self.auto_status.set(
                    "Ejecutando ciclo en el robot real."
                )

            else:

                self.auto_status.set(
                    "Movimiento no iniciado: " + self.status.get()
                )

        except Exception as exc:

            self.preview = None

            self.auto_status.set(str(exc))


    def stop_auto(self):

        if self.auto_future is not None:

            self.auto_future.cancel()

        self.auto_future = None
        self.auto_path = None
        self.auto_running = False

        self.stop()

        self.auto_status.set(
            "Operación automática detenida."
        )

        self.auto_step.set(
            "Captura o calcula nuevamente."
        )


    def auto_home(self):

        if self.real_mode:

            self.auto_status.set(
                "HOME automático disponible solo en virtual."
            )

            return

        self.stop_auto()

        self.home()


    # ========================================================
    # ACTUALIZACIÓN DE LA TERCERA PESTAÑA
    # ========================================================

    def refresh_auto(self):

        if hasattr(self, "auto_controller_status"):
            self.auto_controller_status.set(
                self.status.get()
            )


        if self.closed:
            return

        try:

            self.check_auto_future()

            if self.auto_running:

                if self.trajectory is None:

                    self.auto_running = False

                    self.auto_path = None

                    self.auto_status.set(
                        self.status.get()
                    )

                    self.auto_step.set(
                        "Comprueba la posición en RViz2."
                    )

                else:

                    elapsed = (
                        time.monotonic()
                        - self.trajectory.start
                    )

                    progress = min(
                        100.0,
                        100.0 * elapsed
                        / self.trajectory.duration
                    )

                    self.auto_status.set(
                        f"{'Real' if self.real_mode else 'Virtual'}: "
                        f"{progress:.1f}%"
                    )

            if self.tabs.select() != str(self.auto_tab):
                return

            canvas = self.auto_canvas

            canvas.delete("all")

            camera_ok = (
                self.frame_msg is not None
                and time.monotonic() - self.frame_time < 2.0
            )

            if not camera_ok:

                canvas.create_text(
                    20,
                    20,
                    anchor="nw",
                    fill="white",
                    text="Sin imagen reciente"
                )

                return

            rgb = self.bridge.imgmsg_to_cv2(
                self.frame_msg,
                desired_encoding="rgb8"
            )

            image = PILImage.fromarray(rgb)

            width = max(1, canvas.winfo_width())
            height = max(1, canvas.winfo_height())

            scale = min(
                width / image.width,
                height / image.height
            )

            iw = max(1, int(image.width * scale))
            ih = max(1, int(image.height * scale))

            image = image.resize(
                (iw, ih),
                PILImage.Resampling.BILINEAR
            )

            self.auto_photo = ImageTk.PhotoImage(image)

            canvas.create_image(
                width // 2,
                height // 2,
                image=self.auto_photo
            )

            ox = (width - iw) / 2
            oy = (height - ih) / 2

            if (
                time.monotonic() - self.detection_time < 2.0
                and self.detections.get("estado") == "detecciones"
            ):

                for piece in self.detections.get("piezas", []):

                    try:

                        u, v = map(float, piece["uv_px"])

                        px = ox + u * scale
                        py = oy + v * scale

                        color = (
                            "#39ff72"
                            if piece.get("clase") == self.auto_piece.get()
                            else "#ffd740"
                        )

                        canvas.create_oval(
                            px - 7,
                            py - 7,
                            px + 7,
                            py + 7,
                            outline=color,
                            width=2
                        )

                        canvas.create_line(
                            px - 10,
                            py,
                            px + 10,
                            py,
                            fill=color,
                            width=2
                        )

                        canvas.create_line(
                            px,
                            py - 10,
                            px,
                            py + 10,
                            fill=color,
                            width=2
                        )

                        canvas.create_text(
                            px,
                            py - 17,
                            text=piece.get("clase", "?"),
                            fill=color,
                            font=("Arial", 10, "bold")
                        )

                    except (KeyError, ValueError, TypeError):

                        continue

        except Exception as exc:

            self.auto_status.set(
                f"Error: {exc}"
            )

        finally:

            if not self.closed:

                self.root.after(
                    100,
                    self.refresh_auto
                )


    def create_slider(

        self,

        parent,

        row,

        label,

        lo,

        hi,

        callback
    ):

        ttk.Label(

            parent,

            text=label

        ).grid(

            row=row,

            column=0,

            sticky="w",

            pady=10
        )

        var = tk.DoubleVar(value=0.0)

        scale = ttk.Scale(

            parent,

            from_=lo,

            to=hi,

            variable=var,

            command=callback
        )

        scale.grid(

            row=row,

            column=1,

            sticky="ew",

            padx=8
        )

        entry = ttk.Entry(

            parent,

            textvariable=var,

            width=11
        )

        entry.grid(

            row=row,

            column=2
        )

        entry.bind(

            "<Return>",

            lambda _: callback(None)
        )

        entry.bind(

            "<KeyRelease>",

            lambda _: self.invalidate_preview()
        )

        return var, scale


    # ========================================================
    # SINCRONIZAR CONTROLES
    # ========================================================

    def sync_all(self, q):

        self.updating = True

        for var, value in zip(

            self.joint_vars,

            np.degrees(q)
        ):

            var.set(
                round(float(value), 3)
            )

        for var, value in zip(

            self.cart_vars,

            self.model.display_pose(q)
        ):

            var.set(
                round(float(value), 3)
            )

        self.updating = False


    def copy_actual(self):

        self.invalidate_preview()

        self.sync_all(self.q)

        self.status.set(
            "Controles sincronizados con la posición actual."
        )


    def invalidate_preview(self):

        self.preview = None


    def read_joint_target(self):

        values = np.array([
            v.get()
            for v in self.joint_vars
        ])

        if not np.all(np.isfinite(values)):

            raise ValueError(
                "Ángulos inválidos."
            )

        return np.radians(values)


    def read_cart_target(self):

        values = np.array([
            v.get()
            for v in self.cart_vars
        ])

        if not np.all(np.isfinite(values)):

            raise ValueError(
                "Coordenadas inválidas."
            )

        return np.r_[

            values[:3] / 1000,

            np.radians(values[3])
        ]


    # ========================================================
    # SLIDERS ARTICULARES
    # ========================================================

    def joint_changed(self, _):

        if self.updating:
            return

        self.invalidate_preview()

        if self.trajectory is not None:
            return

        try:

            target = self.read_joint_target()

            cart = self.model.display_pose(target)

            self.updating = True

            for var, value in zip(

                self.cart_vars,

                cart
            ):

                var.set(
                    round(float(value), 3)
                )

            self.updating = False

            self.status.set(
                "Objetivo articular actualizado."
            )

        except (ValueError, tk.TclError):

            self.updating = False


    # ========================================================
    # SLIDERS CARTESIANOS
    # ========================================================

    def cart_changed(self, _):

        if self.updating:
            return

        self.invalidate_preview()

        self.status.set(

            "Objetivo cartesiano seleccionado. "
            "Pulsa Mover cartesiano."
        )


    # ========================================================
    # MODO VIRTUAL
    # ========================================================

    def enable_virtual(self):

        self.stop()

        self.real_mode = False

        self.mode_text.set(

            "MODO VIRTUAL - SIN LÍMITES ARTICULARES"
        )

        for scale in self.joint_scales:

            scale.configure(
                from_=-180,
                to=180
            )

        self.sync_all(self.q)

        self.status.set(
            "Modo virtual habilitado."
        )


    # ========================================================
    # MODO REAL
    # ========================================================

    def enable_real(self):

        if (
            getattr(self, "auto_running", False)
            or getattr(self, "auto_future", None) is not None
        ):

            messagebox.showwarning(
                "Operación automática",
                "Detén primero el ciclo automático."
            )

            return


        self.stop()

        if not self.robot.connected():

            self.status.set(

                "Controlador no disponible "
                "o conflicto de nodos."
            )

            return

        if not self.config.verified:

            messagebox.showwarning(

                "Configuración pendiente",

                "Verifica los límites y la calibración "
                "en limites_phantom.json."
            )

            return

        if not self.config.valid_real(
            self.robot.real_q
        ):

            self.status.set(

                "La posición física medida está "
                "fuera de los rangos configurados."
            )

            return

        self.real_mode = True

        self.q = self.robot.measured_model()

        lo, hi = self.config.model_limits()

        for i, scale in enumerate(
            self.joint_scales
        ):

            scale.configure(

                from_=np.degrees(lo[i]),

                to=np.degrees(hi[i])
            )

        self.mode_text.set(
            "MODO REAL"
        )

        self.sync_all(self.q)

        self.status.set(

            "Robot sincronizado. Verifica que coincida "
            "con el gemelo antes de activar el torque."
        )


    # ========================================================
    # ACTIVACIÓN Y DESACTIVACIÓN DEL TORQUE
    # ========================================================

    def set_torque(self, enabled):

        self.stop()

        if enabled:

            if not self.real_mode:

                self.status.set(
                    "Conecta primero el robot real."
                )

                return

            if not self.robot.connected():
                return

            if not self.config.valid_real(
                self.robot.real_q
            ):

                return

            accepted = messagebox.askyesno(

                "Activar torque",

                "Verifica que el robot esté despejado "
                "y sin consignas anteriores peligrosas.\n\n"

                "¿Activar torque?"
            )

        else:

            accepted = messagebox.askyesno(

                "Desactivar torque",

                "Apoya o sujeta el brazo antes de continuar.\n\n"

                "El robot puede caer por gravedad.\n\n"

                "¿Desactivar torque?"
            )

        if not accepted:
            return

        def callback(success, message):

            self.status.set(
                f"Torque: {message}"
            )

        self.robot.request_torque(
            enabled,
            callback
        )


    # ========================================================
    # MOVER POR ÁNGULOS ARTICULARES
    # ========================================================

    def move_joint(self):

        if self.busy():
            return

        try:

            target = self.read_joint_target()

            if self.real_mode:

                if not self.robot.connected():
                    return

                self.q = self.robot.measured_model()

            path = np.array([
                self.q.copy(),
                target
            ])

            self.prepare_path(
                path,
                "PTP articular"
            )

        except (ValueError, tk.TclError) as exc:

            self.status.set(str(exc))


    # ========================================================
    # MOVER POR COORDENADAS CARTESIANAS
    # ========================================================

    def move_cartesian(self):

        if self.busy():
            return

        try:

            target = self.read_cart_target()

        except (ValueError, tk.TclError):

            self.status.set(
                "Coordenadas inválidas."
            )

            return

        if self.real_mode:

            if not self.robot.connected():
                return

            self.q = self.robot.measured_model()

        q0 = self.q.copy()

        real = self.real_mode

        motion = self.motion_type.get()

        self.preview = None

        self.plan_mode = real

        self.status.set(

            f"Calculando trayectoria {motion}..."
        )

        def calculate():

            if motion == "LIN":

                return self.model.linear_path(

                    q0,

                    target,

                    real=real
                )

            solution = self.model.ik(

                target,

                q0,

                real=real
            )

            if solution is None:

                if real:

                    self.model.diagnose(
                        target,
                        q0
                    )

                raise RuntimeError(

                    "No se encontró una solución válida. "
                    "Revisa el diagnóstico de la terminal."
                )

            return np.array([
                q0,
                solution
            ])

        self.future = self.worker.submit(
            calculate
        )

        self.plan_type = motion


    # ========================================================
    # COMPROBAR CÁLCULO DE TRAYECTORIA
    # ========================================================

    def check_future(self):

        if self.future is None:
            return

        if not self.future.done():
            return

        future = self.future

        self.future = None

        if self.plan_mode is None:

            self.status.set(
                "Planificación cancelada."
            )

            return

        if self.plan_mode != self.real_mode:

            return

        try:

            path = future.result()

            self.prepare_path(
                path,
                self.plan_type
            )

        except Exception as exc:

            self.status.set(str(exc))


    def busy(self):

        if getattr(self, "auto_future", None) is not None:

            self.status.set(
                "Hay una planificación automática activa."
            )

            return True


        if self.trajectory is not None:

            self.status.set(

                "Hay una trayectoria en ejecución."
            )

            return True

        if self.future is not None:

            self.status.set(

                "Hay una planificación en curso."
            )

            return True

        return False


    # ========================================================
    # PREPARAR TRAYECTORIA
    # ========================================================

    def prepare_path(self, path, motion, stops=None):

        if not np.all(np.isfinite(path)):

            self.status.set(
                "Trayectoria inválida."
            )

            return

        self.sync_all(path[-1])

        if not self.real_mode:

            self.trajectory = Trajectory(path, stops)

            self.status.set(
                f"Ejecutando {motion} virtual."
            )

            return

        hardware_path = np.array([

            self.config.model_to_real(q)

            for q in path
        ])

        if not all(

            self.config.valid_real(q)

            for q in hardware_path
        ):

            self.status.set(

                "La trayectoria excede los "
                "límites físicos configurados."
            )

            return

        self.preview = {

            "path": path.copy(),

            "motion": motion,
            "stops": stops
        }

        print("\n=== PLAN DE MOVIMIENTO ===")

        print("Tipo:", motion)

        print(
            "Inicio [°]:",
            np.round(
                np.degrees(hardware_path[0]),
                3
            )
        )

        print(
            "Destino [°]:",
            np.round(
                np.degrees(hardware_path[-1]),
                3
            )
        )

        print(
            "TCP objetivo:",
            self.model.display_pose(path[-1])
        )

        print("==========================\n")

        self.status.set(

            f"Plan {motion} calculado. "

            "Revisa los ángulos y confirma que "

            "el recorrido esté despejado. "

            "Pulsa EJECUTAR PLAN REAL."
        )


    # ========================================================
    # EJECUTAR MOVIMIENTO FÍSICO
    # ========================================================

    def execute_preview(self):

        if not self.real_mode:
            return

        if self.preview is None:

            self.status.set(
                "Primero calcula una trayectoria."
            )

            return

        if self.busy():
            return

        if not self.robot.connected():

            self.status.set(
                "Controlador no disponible."
            )

            return

        if not self.robot.torque_enabled:

            self.status.set(
                "Activa primero el torque."
            )

            return

        if self.robot.torque_future is not None:
            return

        path = self.preview["path"].copy()

        measured = self.robot.measured_model()

        # Verificar que el robot no haya cambiado
        # de posición desde la planificación.

        if np.max(

            np.abs(measured - path[0])

        ) > np.radians(1.0):

            self.preview = None

            self.status.set(

                "La posición inicial cambió. "
                "Vuelve a calcular la trayectoria."
            )

            return

        if not self.config.valid_real(
            self.robot.real_q
        ):

            self.status.set(
                "Posición física fuera de rango."
            )

            return

        path[0] = measured

        self.trajectory = Trajectory(path, self.preview.get("stops"))

        self.preview = None

        self.status.set(

            f"Movimiento físico iniciado: "

            f"{self.trajectory.duration:.2f} s."
        )


    # ========================================================
    # ACTUALIZAR MOVIMIENTO
    # ========================================================

    def update_motion(self):

        if self.trajectory is None:
            return

        tr = self.trajectory

        q, finished, elapsed = tr.sample()

        if not self.real_mode:

            self.q = q

            if finished:

                self.trajectory = None

                self.sync_all(self.q)

                self.status.set(
                    "Movimiento virtual terminado."
                )

            return

        if not self.robot.connected():

            self.stop()

            self.status.set(
                "Movimiento interrumpido: sin comunicación."
            )

            return

        if not self.robot.torque_enabled:

            self.stop()

            self.status.set(
                "Movimiento interrumpido: torque no confirmado."
            )

            return

        if not self.config.valid_real(
            self.robot.real_q
        ):

            self.stop()

            self.status.set(
                "Posición medida fuera de rango."
            )

            return

        measured = self.robot.measured_model()

        tracking_error = np.max(

            np.abs(
                tr.last_command - measured
            )
        )

        if tracking_error > MAX_TRACKING_ERROR:

            self.stop()

            self.status.set(

                f"Error de seguimiento: "

                f"{np.degrees(tracking_error):.2f}°."
            )

            return

        # Esperar al motor si comienza a retrasarse.
        # Se conserva la protección máxima de seguimiento.

        now = time.monotonic()

        if not hasattr(tr, "last_update"):
            tr.last_update = now

        dt_real = now - tr.last_update
        tr.last_update = now

        if tracking_error > np.radians(6.0):

            if not hasattr(tr, "waiting_since"):
                tr.waiting_since = now

            if now - tr.waiting_since > 3.0:

                self.stop()

                self.status.set(
                    "Motor sin recuperación de seguimiento."
                )

                return

            # Congelar el avance temporal.
            tr.start += dt_real

            self.status.set(
                f"Esperando recuperación: "
                f"{np.degrees(tracking_error):.2f} grados."
            )

            return

        if hasattr(tr, "waiting_since"):
            del tr.waiting_since

        q, finished, elapsed = tr.sample()

        hardware_q = self.config.model_to_real(q)

        if not self.robot.publish_real(hardware_q):

            self.stop()

            self.status.set(
                "No fue posible enviar el comando."
            )

            return

        tr.last_command = q.copy()

        progress = min(
            100.0,
            100.0 * elapsed / tr.duration
        )

        self.status.set(

            f"Movimiento: {progress:.1f}% | "

            f"Seguimiento: "

            f"{np.degrees(tracking_error):.2f}°"
        )

        if finished:

            final_error = np.max(

                np.abs(
                    tr.path[-1] - measured
                )
            )

            if final_error < FINAL_TRACKING_ERROR:

                self.trajectory = None

                self.sync_all(measured)

                self.status.set(

                    "Movimiento físico terminado."
                )

            elif elapsed > tr.duration + 3.0:

                self.stop()

                self.status.set(

                    "Fin de trayectoria sin "
                    "confirmación de posición."
                )


    # ========================================================
    # HOME
    # ========================================================

    def home(self):

        if self.busy():
            return

        if self.real_mode:

            if not self.robot.connected():
                return

            self.q = self.robot.measured_model()

            target = self.config.real_to_model(
                self.config.home
            )

        else:

            target = np.zeros(4)

        self.prepare_path(

            np.array([
                self.q.copy(),
                target
            ]),

            "Home"
        )


    # ========================================================
    # GUARDAR Y CARGAR POSES
    # ========================================================

    def get_poses(self):

        if not POSE_FILE.exists():

            return {}

        return json.loads(
            POSE_FILE.read_text()
        )


    def save_pose(self):

        if self.busy():
            return

        name = simpledialog.askstring(

            "Guardar pose",

            "Nombre de la posición:"
        )

        if not name:
            return

        try:

            poses = self.get_poses()

            poses[name] = {

                "joint_deg": np.degrees(
                    self.q
                ).tolist(),

                "cartesian": self.model.display_pose(
                    self.q
                ).tolist(),

                "tool": "suction_cup"
            }

            POSE_FILE.write_text(

                json.dumps(
                    poses,
                    indent=4
                ),

                encoding="utf-8"
            )

            self.status.set(
                f"Pose '{name}' guardada."
            )

        except Exception as exc:

            self.status.set(str(exc))


    def load_pose(self):

        if self.busy():
            return

        try:

            poses = self.get_poses()

            if not poses:

                self.status.set(
                    "No hay poses guardadas."
                )

                return

            window = tk.Toplevel(self.root)

            window.title(
                "Poses almacenadas"
            )

            window.geometry("350x300")

            box = tk.Listbox(window)

            box.pack(

                fill="both",

                expand=True,

                padx=10,

                pady=10
            )

            names = list(poses.keys())

            for name in names:

                box.insert(
                    tk.END,
                    name
                )

            def select():

                index = box.curselection()

                if not index:
                    return

                name = names[index[0]]

                data = poses[name]

                if data.get("tool") != "suction_cup":

                    self.status.set(
                        "La pose utiliza otra herramienta."
                    )

                    return

                q = np.radians(
                    data["joint_deg"]
                )

                if (
                    q.shape != (4,)
                    or not np.all(np.isfinite(q))
                ):

                    self.status.set(
                        "Pose almacenada inválida."
                    )

                    return

                self.invalidate_preview()

                self.sync_all(q)

                self.status.set(

                    f"Pose '{name}' cargada. "

                    "Pulsa Mover articular para planificar."
                )

                window.destroy()

            ttk.Button(

                window,

                text="Cargar",

                command=select

            ).pack(pady=10)

        except Exception as exc:

            self.status.set(str(exc))


    # ========================================================
    # DETENER ENVÍO
    # ========================================================

    def stop(self):

        if getattr(self, "auto_running", False):

            self.auto_running = False
            self.auto_path = None

            self.auto_status.set(
                "Ciclo automático interrumpido."
            )

        if getattr(self, "auto_future", None) is not None:

            self.auto_future.cancel()

            self.auto_future = None
            self.auto_path = None


        self.trajectory = None

        self.preview = None

        self.plan_mode = None

        if self.future is not None:

            self.future.cancel()

        self.status.set(

            "Envío detenido. El controlador físico "

            "puede mantener la última consigna."
        )


    # ========================================================
    # CICLO DE ACTUALIZACIÓN
    # ========================================================

    def tick(self):

        if self.closed:
            return

        # Procesar los mensajes ROS sin bloquear Tkinter.

        for _ in range(5):

            rclpy.spin_once(

                self.node,

                timeout_sec=0
            )

        connected = self.robot.connected()

        if not connected:

            self.robot.torque_enabled = False

            if self.real_mode:

                self.stop()

                self.real_mode = False

                self.mode_text.set(
                    "MODO VIRTUAL"
                )

                self.status.set(

                    "Comunicación perdida. "

                    "Movimiento físico deshabilitado."
                )

        if self.real_mode and connected:

            self.q = self.robot.measured_model()

        self.check_future()

        self.update_motion()

        self.robot.publish_visual(self.q)

        self.connection.set(

            "Controlador físico: "

            + (

                "DISPONIBLE"

                if connected

                else "NO DISPONIBLE / CONFLICTO"
            )
        )

        self.torque_status.set(

            "TORQUE: "

            + (

                "ACTIVACIÓN CONFIRMADA"

                if self.robot.torque_enabled

                else "NO CONFIRMADO"
            )
        )

        p = self.model.display_pose(
            self.q
        )

        angles = np.degrees(self.q)

        self.actual.set(

            f"TCP actual: "

            f"X={p[0]:.2f} mm   "

            f"Y={p[1]:.2f} mm   "

            f"Z={p[2]:.2f} mm   "

            f"φ={p[3]:.2f}°\n\n"

            f"Base={angles[0]:.2f}°   "

            f"Hombro={angles[1]:.2f}°   "

            f"Codo={angles[2]:.2f}°   "

            f"Muñeca={angles[3]:.2f}°"
        )

        self.root.after(

            int(DT * 1000),

            self.tick
        )


    def close(self):

        if self.real_mode:

            accepted = messagebox.askyesno(

                "Cerrar programa",

                "El controlador puede mantener el torque "
                "y la última consigna.\n\n"

                "¿Cerrar?"
            )

            if not accepted:
                return

        self.stop()

        self.closed = True

        self.worker.shutdown(

            wait=False,

            cancel_futures=True
        )

        self.root.destroy()


# ============================================================
# PROGRAMA PRINCIPAL
# ============================================================

def main():

    config = HardwareConfig()

    share = Path(

        get_package_share_directory(

            "phantomx_pincher_description"
        )
    )

    # Generar el URDF con la ventosa activada.

    xml = subprocess.check_output(

        [

            "xacro",

            str(

                share
                / "urdf/phantomx_pincher.urdf.xacro"
            ),

            "name:=phantomx_pincher",

            "prefix:=phantomx_pincher_",

            "use_suction_cup:=true",

            "ros2_control:=false",

            "ros2_controller_parameters:=unused.yaml",

            "mimic_finger_joints:=true",

            "collision:=true"
        ],

        text=True
    )

    model = Model(xml, config)

    rclpy.init()

    node = rclpy.create_node(

        "control_integral_phantom"
    )

    processes = []

    try:

        # Comprobar que no existen otros publicadores.

        deadline = time.monotonic() + 2.0

        while time.monotonic() < deadline:

            rclpy.spin_once(

                node,

                timeout_sec=0.1
            )

        for topic in (

            "/robot_description",

            "/joint_states",

            COMMAND_TOPIC
        ):

            if node.count_publishers(topic):

                raise RuntimeError(

                    f"Existe otro publicador en {topic}.\n"

                    "Cierra los sliders o programas anteriores."
                )

        with tempfile.TemporaryDirectory(

            prefix="phantom_integral_"

        ) as directory:

            params_file = (

                Path(directory)
                / "robot_params.yaml"
            )

            # Formato YAML que funcionó anteriormente.

            params_file.write_text(

                'robot_state_publisher:\n'

                '  ros__parameters:\n'

                '    use_sim_time: false\n'

                '    publish_frequency: 50.0\n'

                '    robot_description: |\n'

                + ''.join(

                    '      ' + line + '\n'

                    for line in xml.splitlines()
                ),

                encoding="utf-8"
            )

            rsp = subprocess.Popen([

                "ros2",

                "run",

                "robot_state_publisher",

                "robot_state_publisher",

                "--ros-args",

                "--params-file",

                str(params_file)
            ])

            processes.append(rsp)

            deadline = time.monotonic() + 8.0

            while not node.count_publishers(
                "/robot_description"
            ):

                if rsp.poll() is not None:

                    raise RuntimeError(

                        "Robot State Publisher terminó "
                        "inesperadamente."
                    )

                if time.monotonic() > deadline:

                    raise RuntimeError(

                        "No se recibió robot_description."
                    )

                rclpy.spin_once(

                    node,

                    timeout_sec=0.1
                )

            # Abrir RViz.

            processes.append(

                subprocess.Popen([

                    "rviz2",

                    "-d",

                    str(
                        share / "rviz/view.rviz"
                    )
                ])
            )

            robot = RobotInterface(

                node,

                model,

                config
            )

            root = tk.Tk()

            app = App(

                root,

                node,

                model,

                robot,

                config
            )

            root.protocol(

                "WM_DELETE_WINDOW",

                app.close
            )

            root.mainloop()

    except KeyboardInterrupt:

        pass

    finally:

        for p in reversed(processes):

            if p.poll() is None:

                p.terminate()

        for p in processes:

            try:

                p.wait(timeout=4)

            except subprocess.TimeoutExpired:

                p.kill()

                p.wait()

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


# ============================================================
# EJECUCIÓN
# ============================================================

if __name__ == "__main__":

    main()
