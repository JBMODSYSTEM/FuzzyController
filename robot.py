import os
import shutil
import tempfile
import time

import numpy as np
from scipy.integrate import solve_ivp

try:
    import pybullet as p
    import pybullet_data
except ImportError as exc:  # pragma: no cover
    raise ImportError(
        "PyBullet no está instalado. Ejecuta: pip install pybullet"
    ) from exc


# ============================================================
# NOMINAL DYNAMIC RESPONSE OF A TWO-DEGREE-OF-FREEDOM
# ROBOTIC MANIPULATOR
#
# Robot planar 2R en configuración vertical.
# La dinámica se resuelve con un modelo nominal sin lógica difusa,
# sin alpha-cuts y sin controladores externos.
# El movimiento se excita con torques sinusoidales acotados.
# ============================================================


# ============================================================
# Nominal physical parameters
# ============================================================

# Parámetros físicos nominales del manipulador.
params = {
    "m1": 1.00,
    "m2": 0.80,
    "l1": 1.00,
    "l2": 0.80,
    "lc1": 0.50,
    "lc2": 0.40,
    "I1": 0.083,
    "I2": 0.043,
    "b1": 0.05,
    "b2": 0.05,
    "g": 9.81,
}


# ============================================================
# Denavit-Hartenberg parameters
# ============================================================

# Convención DH estándar para el brazo planar 2R.
# El soporte visual no se incluye en la tabla porque solo eleva la
# representación gráfica; la cinemática del brazo sigue siendo la de 2R.
DH_PARAMETERS = (
    {
        "joint": 1,
        "a": params["l1"],
        "alpha": 0.0,
        "d": 0.0,
        "theta": "q1",
    },
    {
        "joint": 2,
        "a": params["l2"],
        "alpha": 0.0,
        "d": 0.0,
        "theta": "q2",
    },
)


def get_dh_parameters():
    """Devuelve la tabla Denavit-Hartenberg del manipulador 2R."""

    return DH_PARAMETERS


# ============================================================
# Input torques
# ============================================================

def input_torque(t):
    """Calcula los torques de entrada sinusoidales en el instante t."""

    tau1 = 1.50 * np.sin(2.0 * np.pi * 0.50 * t)
    tau2 = 1.00 * np.sin(2.0 * np.pi * 0.75 * t)
    return np.array([tau1, tau2])


# ============================================================
# Dynamic model matrices
# ============================================================

def inertia_matrix(q, p_):
    """Construye la matriz de inercia M(q) del robot."""

    q1, q2 = q

    m1 = p_["m1"]
    m2 = p_["m2"]
    l1 = p_["l1"]
    lc1 = p_["lc1"]
    lc2 = p_["lc2"]
    I1 = p_["I1"]
    I2 = p_["I2"]

    M11 = (
        I1
        + I2
        + m1 * lc1**2
        + m2 * (l1**2 + lc2**2 + 2.0 * l1 * lc2 * np.cos(q2))
    )

    M12 = I2 + m2 * (lc2**2 + l1 * lc2 * np.cos(q2))
    M21 = M12
    M22 = I2 + m2 * lc2**2

    return np.array([[M11, M12], [M21, M22]])


def coriolis_matrix(q, dq, p_):
    """Construye la matriz de Coriolis y centrífuga C(q, dq)."""

    q1, q2 = q
    dq1, dq2 = dq

    m2 = p_["m2"]
    l1 = p_["l1"]
    lc2 = p_["lc2"]

    h = -m2 * l1 * lc2 * np.sin(q2)

    C11 = h * dq2
    C12 = h * (dq1 + dq2)
    C21 = -h * dq1
    C22 = 0.0

    return np.array([[C11, C12], [C21, C22]])


def gravity_vector(q, p_):
    """Calcula el vector de gravedad G(q)."""

    q1, q2 = q

    m1 = p_["m1"]
    m2 = p_["m2"]
    l1 = p_["l1"]
    lc1 = p_["lc1"]
    lc2 = p_["lc2"]
    g = p_["g"]

    G1 = (m1 * lc1 + m2 * l1) * g * np.cos(q1) + m2 * lc2 * g * np.cos(q1 + q2)
    G2 = m2 * lc2 * g * np.cos(q1 + q2)

    return np.array([G1, G2])


def friction_vector(dq, p_):
    """Calcula el vector de fricción viscosa F(dq)."""

    dq1, dq2 = dq

    b1 = p_["b1"]
    b2 = p_["b2"]

    return np.array([b1 * dq1, b2 * dq2])


# ============================================================
# State-space dynamic model
# ============================================================

def robot_dynamics(t, x, p_):
    """Define la dinámica en espacio de estados del manipulador."""

    q = x[0:2]
    dq = x[2:4]

    # Se construyen los términos dinámicos del modelo.
    M = inertia_matrix(q, p_)
    C = coriolis_matrix(q, dq, p_)
    G = gravity_vector(q, p_)
    F = friction_vector(dq, p_)
    tau = input_torque(t)

    # Se despeja la aceleración articular a partir de la ecuación dinámica.
    ddq = np.linalg.solve(M, tau - C @ dq - G - F)

    # Se forma el vector de derivadas del estado.
    dx = np.zeros(4)
    dx[0:2] = dq
    dx[2:4] = ddq
    return dx


# ============================================================
# Simulation parameters
# ============================================================

# Tiempo de muestreo, horizonte de simulación y vector temporal.
Ts = 0.001
Tf = 5.0
t_eval = np.arange(0.0, Tf + Ts, Ts)

# Condición inicial: posiciones y velocidades articulares en cero.
x0 = np.array([0.0, 0.0, 0.0, 0.0])


# ============================================================
# Numerical simulation
# ============================================================

def simulate_motion():
    """Integra la dinámica nominal y devuelve la solución temporal."""

    return solve_ivp(
        fun=lambda t, x: robot_dynamics(t, x, params),
        t_span=(0.0, Tf),
        y0=x0,
        t_eval=t_eval,
        method="RK45",
        rtol=1e-8,
        atol=1e-10,
    )


# ============================================================
# PyBullet visualisation
# ============================================================

def create_2r_robot_visual():
    """Crea la escena y carga el modelo Panda (estructura URDF con mallas)."""

    data_path = pybullet_data.getDataPath()
    p.setAdditionalSearchPath(data_path)
    p.resetSimulation()
    p.setGravity(0.0, 0.0, 0.0)
    p.setRealTimeSimulation(0)
    p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)

    # Se crea un piso simple con un bloque estático para no depender de plane.urdf.
    ground_collision = p.createCollisionShape(
        shapeType=p.GEOM_BOX,
        halfExtents=[5.0, 5.0, 0.01],
    )
    ground_visual = p.createVisualShape(
        shapeType=p.GEOM_BOX,
        halfExtents=[5.0, 5.0, 0.01],
        rgbaColor=[0.85, 0.85, 0.85, 1.0],
    )
    p.createMultiBody(
        baseMass=0.0,
        baseCollisionShapeIndex=ground_collision,
        baseVisualShapeIndex=ground_visual,
        basePosition=[0.0, 0.0, -0.01],
    )

    # Se localiza panda.urdf en pybullet_data o en assets del proyecto.
    project_dir = os.path.dirname(os.path.abspath(__file__))
    panda_candidates = [
        os.path.join(data_path, "franka_panda", "panda.urdf"),
        os.path.join(project_dir, "assets", "franka_panda", "panda.urdf"),
    ]
    panda_source_urdf = next((path for path in panda_candidates if os.path.exists(path)), None)

    if panda_source_urdf is None:
        raise FileNotFoundError(
            "No se encontró panda.urdf ni en pybullet_data ni en assets/franka_panda."
        )

    # Se copia la carpeta franka_panda a una ruta ASCII temporal para evitar
    # problemas de carga por acentos en el path del proyecto/entorno.
    src_franka_dir = os.path.dirname(panda_source_urdf)
    ascii_assets_root = os.path.join(tempfile.gettempdir(), "pybullet_ascii_assets")
    dst_franka_dir = os.path.join(ascii_assets_root, "franka_panda")
    shutil.copytree(src_franka_dir, dst_franka_dir, dirs_exist_ok=True)

    panda_urdf = os.path.join(dst_franka_dir, "panda.urdf")

    robot_id = p.loadURDF(
        panda_urdf,
        basePosition=[0.0, 0.0, 0.0],
        useFixedBase=True,
        flags=p.URDF_USE_INERTIA_FROM_FILE,
    )

    # Se ajusta la cámara para observar el brazo desde un ángulo útil.
    p.resetDebugVisualizerCamera(
        cameraDistance=1.9,
        cameraYaw=35,
        cameraPitch=-28,
        cameraTargetPosition=[0.1, 0.0, 0.55],
    )

    return robot_id


def animate_trajectory(solution):
    """Reproduce la trayectoria calculada sobre el modelo visual de PyBullet."""

    # Si ya existe una conexión previa, se cierra antes de abrir una nueva.
    if p.isConnected():
        p.disconnect()

    # Se abre la ventana gráfica de PyBullet.
    p.connect(p.GUI)
    p.setTimeStep(Ts)
    p.setPhysicsEngineParameter(fixedTimeStep=Ts, numSubSteps=1)

    # Se crea el robot visual que se va a animar.
    robot_id = create_2r_robot_visual()

    # Se extraen las trayectorias de posición articular de la solución numérica.
    t = solution.t
    q1 = solution.y[0, :]
    q2 = solution.y[1, :]

    # Se asocia la trayectoria 2R a las dos primeras articulaciones del Panda.
    panda_joint1 = 0
    panda_joint2 = 1
    q1_limits = (-2.9671, 2.9671)
    q2_limits = (-1.8326, 1.8326)

    # Se inicializan el resto de articulaciones para mantener una pose neutra.
    for joint_idx in range(p.getNumJoints(robot_id)):
        p.resetJointState(robot_id, joint_idx, 0.0)

    # Se actualizan las articulaciones una muestra a la vez para mostrar el movimiento.
    for k in range(len(t)):
        q1_cmd = float(np.clip(q1[k], q1_limits[0], q1_limits[1]))
        q2_cmd = float(np.clip(q2[k], q2_limits[0], q2_limits[1]))
        p.resetJointState(robot_id, panda_joint1, q1_cmd)
        p.resetJointState(robot_id, panda_joint2, q2_cmd)
        p.stepSimulation()
        time.sleep(Ts)

    # Se cierra la conexión gráfica al terminar la animación.
    p.disconnect()


def main():
    """Punto de entrada principal: simula y luego visualiza la trayectoria."""

    solution = simulate_motion()
    animate_trajectory(solution)


# Si el archivo se ejecuta directamente, se lanza la simulación y la animación.
if __name__ == "__main__":
    main()