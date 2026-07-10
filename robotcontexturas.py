import numpy as np
import pybullet as p
import pybullet_data
import time
import os
import shutil
import tempfile
from scipy.integrate import solve_ivp

# ============================================================
# NOMINAL DYNAMIC RESPONSE OF A TWO-DEGREE-OF-FREEDOM
# ROBOTIC MANIPULATOR
#
# Same trajectory used in main.py, animated on a Panda robot.
#
# Modelo cinemático/dinámico:
# - GDL 1: q1, eje principal del movimiento.
# - GDL 2: q2, eje secundario del movimiento.
# - La animación del Panda solo representa visualmente esa trayectoria.
# ============================================================


# ============================================================
# Nominal physical parameters
# ============================================================

params = {
    # Masa de cada eslabón.
    "m1": 1.00,
    "m2": 0.80,
    # Longitud total de cada eslabón.
    "l1": 1.00,
    "l2": 0.80,
    # Centro de masa medido desde la articulación proximal.
    "lc1": 0.50,
    "lc2": 0.40,
    # Inercia rotacional alrededor del centro de masa.
    "I1": 0.083,
    "I2": 0.043,
    # Fricción viscosa en cada eje.
    "b1": 0.05,
    "b2": 0.05,
    # Gravedad.
    "g": 9.81,
}


def input_torque(t):
    """Same bounded sinusoidal torques used in main.py."""

    # Torque que excita el GDL 1 (eje principal).
    tau1 = 1.50 * np.sin(2.0 * np.pi * 0.50 * t)
    # Torque que excita el GDL 2 (eje secundario).
    tau2 = 1.00 * np.sin(2.0 * np.pi * 0.75 * t)
    return np.array([tau1, tau2])


def inertia_matrix(q, p_):
    """Matriz de inercia M(q) del modelo 2R."""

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
    """Matriz de Coriolis y centrífuga C(q, dq)."""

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
    """Vector de gravedad G(q)."""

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
    """Fricción viscosa lineal en cada articulación."""

    dq1, dq2 = dq

    b1 = p_["b1"]
    b2 = p_["b2"]

    return np.array([b1 * dq1, b2 * dq2])


def robot_dynamics(t, x, p_):
    """Ecuación de estado: x = [q1, q2, dq1, dq2]."""

    q = x[0:2]
    dq = x[2:4]

    # Se calculan los términos físicos del modelo nominal.
    M = inertia_matrix(q, p_)
    C = coriolis_matrix(q, dq, p_)
    G = gravity_vector(q, p_)
    F = friction_vector(dq, p_)
    tau = input_torque(t)

    # Se despeja la aceleración articular.
    ddq = np.linalg.solve(M, tau - C @ dq - G - F)

    dx = np.zeros(4)
    dx[0:2] = dq
    dx[2:4] = ddq
    return dx


Ts = 0.001
Tf = 5.0
t_eval = np.arange(0.0, Tf + Ts, Ts)

# Estado inicial: q1 = 0, q2 = 0, dq1 = 0, dq2 = 0.
x0 = np.array([0.0, 0.0, 0.0, 0.0])


def simulate_motion():
    """Integra la trayectoria nominal de los 2 GDL."""

    return solve_ivp(
        fun=lambda t, x: robot_dynamics(t, x, params),
        t_span=(0.0, Tf),
        y0=x0,
        t_eval=t_eval,
        method="RK45",
        rtol=1e-8,
        atol=1e-10,
    )


def create_panda_visual():
    """Load Panda with ASCII-safe fallback paths and a simple ground."""

    # Este bloque es solo visual: no cambia la dinámica calculada arriba.
    data_path = pybullet_data.getDataPath()
    p.setAdditionalSearchPath(data_path)
    p.resetSimulation()
    p.setGravity(0.0, 0.0, -9.81)
    p.setRealTimeSimulation(0)
    p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)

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

    p.resetDebugVisualizerCamera(
        cameraDistance=1.9,
        cameraYaw=35,
        cameraPitch=-28,
        cameraTargetPosition=[0.1, 0.0, 0.55],
    )

    return robot_id


def animate_trajectory(solution):
    """Reproduce en el Panda la trayectoria calculada para q1 y q2."""

    if p.isConnected():
        p.disconnect()

    p.connect(p.GUI)
    p.setTimeStep(Ts)
    p.setPhysicsEngineParameter(fixedTimeStep=Ts, numSubSteps=1)

    robot_id = create_panda_visual()

    t = solution.t
    q1 = solution.y[0, :]
    q2 = solution.y[1, :]

    # Mapeo de articulaciones del Panda:
    # - panda_lower_fixed: eje inferior fijo (no participa en el movimiento).
    # - panda_main_joint: eje superior principal, asociado a q1.
    # - panda_secondary_joint: eje superior secundario, asociado a q2.
    panda_lower_fixed = 0
    panda_main_joint = 1
    panda_secondary_joint = 2
    q1_limits = (-2.9671, 2.9671)
    q2_limits = (-1.8326, 1.8326)

    # Se deja todo en cero al inicio para arrancar desde una postura neutra.
    for joint_idx in range(p.getNumJoints(robot_id)):
        p.resetJointState(robot_id, joint_idx, 0.0)

    p.resetJointState(robot_id, panda_lower_fixed, 0.0)

    for k in range(len(t)):
        # Se limita la trayectoria al rango admisible de cada articulación.
        q1_cmd = float(np.clip(q1[k], q1_limits[0], q1_limits[1]))
        q2_cmd = float(np.clip(q2[k], q2_limits[0], q2_limits[1]))
        p.resetJointState(robot_id, panda_lower_fixed, 0.0)
        p.resetJointState(robot_id, panda_main_joint, q1_cmd)
        p.resetJointState(robot_id, panda_secondary_joint, q2_cmd)
        p.stepSimulation()
        time.sleep(Ts)

    p.disconnect()


def main():
    solution = simulate_motion()
    animate_trajectory(solution)


if __name__ == "__main__":
    main()


