import numpy as np
from scipy.integrate import solve_ivp
import matplotlib.pyplot as plt

# ============================================================
# NOMINAL DYNAMIC RESPONSE OF A TWO-DEGREE-OF-FREEDOM
# ROBOTIC MANIPULATOR
#
# Vertical planar 2R robot: g = 9.81
# No fuzzy parameters are used.
# No alpha-cuts are used.
# No controller is used.
# The robot is excited by bounded sinusoidal joint torques.
# ============================================================


# ============================================================
# Nominal physical parameters
# ============================================================

params = {
    "m1": 1.00,       # Mass of link 1 [kg]
    "m2": 0.80,       # Mass of link 2 [kg]

    "l1": 1.00,       # Length of link 1 [m]
    "l2": 0.80,       # Length of link 2 [m]

    "lc1": 0.50,      # Center of mass of link 1 [m]
    "lc2": 0.40,      # Center of mass of link 2 [m]

    "I1": 0.083,      # Moment of inertia of link 1 [kg m^2]
    "I2": 0.043,      # Moment of inertia of link 2 [kg m^2]

    "b1": 0.05,       # Viscous friction coefficient joint 1
    "b2": 0.05,       # Viscous friction coefficient joint 2

    "g": 9.81         # Gravity [m/s^2]
}


# ============================================================
# Input torques
# ============================================================

def input_torque(t):
    """
    Bounded sinusoidal joint torques.
    You can modify amplitudes and frequencies according to your article.
    """

    tau1 = 1.50 * np.sin(2.0 * np.pi * 0.50 * t)
    tau2 = 1.00 * np.sin(2.0 * np.pi * 0.75 * t)

    return np.array([tau1, tau2])


# ============================================================
# Dynamic model matrices
# ============================================================

def inertia_matrix(q, p):
    q1, q2 = q

    m1 = p["m1"]
    m2 = p["m2"]
    l1 = p["l1"]
    lc1 = p["lc1"]
    lc2 = p["lc2"]
    I1 = p["I1"]
    I2 = p["I2"]

    M11 = (
        I1 + I2
        + m1 * lc1**2
        + m2 * (l1**2 + lc2**2 + 2.0 * l1 * lc2 * np.cos(q2))
    )

    M12 = I2 + m2 * (lc2**2 + l1 * lc2 * np.cos(q2))

    M21 = M12

    M22 = I2 + m2 * lc2**2

    M = np.array([
        [M11, M12],
        [M21, M22]
    ])

    return M


def coriolis_matrix(q, dq, p):
    q1, q2 = q
    dq1, dq2 = dq

    m2 = p["m2"]
    l1 = p["l1"]
    lc2 = p["lc2"]

    h = -m2 * l1 * lc2 * np.sin(q2)

    C11 = h * dq2
    C12 = h * (dq1 + dq2)
    C21 = -h * dq1
    C22 = 0.0

    C = np.array([
        [C11, C12],
        [C21, C22]
    ])

    return C


def gravity_vector(q, p):
    q1, q2 = q

    m1 = p["m1"]
    m2 = p["m2"]
    l1 = p["l1"]
    lc1 = p["lc1"]
    lc2 = p["lc2"]
    g = p["g"]

    G1 = (
        (m1 * lc1 + m2 * l1) * g * np.cos(q1)
        + m2 * lc2 * g * np.cos(q1 + q2)
    )

    G2 = m2 * lc2 * g * np.cos(q1 + q2)

    G = np.array([G1, G2])

    return G


def friction_vector(dq, p):
    dq1, dq2 = dq

    b1 = p["b1"]
    b2 = p["b2"]

    F = np.array([
        b1 * dq1,
        b2 * dq2
    ])

    return F


# ============================================================
# State-space dynamic model
# ============================================================

def robot_dynamics(t, x, p):
    """
    State vector:
        x = [q1, q2, dq1, dq2]
    """

    q = x[0:2]
    dq = x[2:4]

    M = inertia_matrix(q, p)
    C = coriolis_matrix(q, dq, p)
    G = gravity_vector(q, p)
    F = friction_vector(dq, p)
    tau = input_torque(t)

    # M(q) ddq = tau - C(q,dq)dq - G(q) - F(dq)
    ddq = np.linalg.solve(M, tau - C @ dq - G - F)

    dx = np.zeros(4)
    dx[0:2] = dq
    dx[2:4] = ddq

    return dx


# ============================================================
# Simulation parameters
# ============================================================

Ts = 0.001
Tf = 5.0
t_eval = np.arange(0.0, Tf + Ts, Ts)

# Initial conditions
q1_0 = 0.0
q2_0 = 0.0
dq1_0 = 0.0
dq2_0 = 0.0

x0 = np.array([q1_0, q2_0, dq1_0, dq2_0])


# ============================================================
# Numerical simulation
# ============================================================

solution = solve_ivp(
    fun=lambda t, x: robot_dynamics(t, x, params),
    t_span=(0.0, Tf),
    y0=x0,
    t_eval=t_eval,
    method="RK45",
    rtol=1e-8,
    atol=1e-10
)


# ============================================================
# Extract results
# ============================================================

t = solution.t

q1 = solution.y[0, :]
q2 = solution.y[1, :]
dq1 = solution.y[2, :]
dq2 = solution.y[3, :]

tau = np.array([input_torque(ti) for ti in t])
tau1 = tau[:, 0]
tau2 = tau[:, 1]


# ============================================================
# Plots
# ============================================================

plt.figure(figsize=(10, 5))
plt.plot(t, q1, label=r"$q_1(t)$")
plt.plot(t, q2, label=r"$q_2(t)$")
plt.xlabel("Time [s]")
plt.ylabel("Joint position [rad]")
plt.title("Nominal joint positions")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


plt.figure(figsize=(10, 5))
plt.plot(t, dq1, label=r"$\dot{q}_1(t)$")
plt.plot(t, dq2, label=r"$\dot{q}_2(t)$")
plt.xlabel("Time [s]")
plt.ylabel("Joint velocity [rad/s]")
plt.title("Nominal joint velocities")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


plt.figure(figsize=(10, 5))
plt.plot(t, tau1, label=r"$\tau_1(t)$")
plt.plot(t, tau2, label=r"$\tau_2(t)$")
plt.xlabel("Time [s]")
plt.ylabel("Torque [N m]")
plt.title("Input torques")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()