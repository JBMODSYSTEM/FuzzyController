import numpy as np
from scipy.integrate import solve_ivp
import matplotlib.pyplot as plt

# ============================================================
# PID TRAJECTORY TRACKING OF A TWO-DEGREE-OF-FREEDOM
# ROBOTIC MANIPULATOR
#
# Vertical planar 2R robot
# Circular Cartesian reference
# Joint-space PID controller
# ============================================================

# ============================================================
# Nominal physical parameters
# ============================================================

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

    "g": 9.81
}

# ============================================================
# PID gains
# ============================================================

Kp = np.diag([120.0, 80.0])
Kd = np.diag([25.0, 18.0])
Ki = np.diag([20.0, 12.0])

integral_limit = np.array([2.0, 2.0])

# ============================================================
# Circular Cartesian reference
# ============================================================

def circular_reference(t, p):
    """
    Circular trajectory in Cartesian space.
    The center and radius must satisfy the 2R reachable workspace.
    """

    l1 = p["l1"]
    l2 = p["l2"]

    xc = 1.00
    yc = 0.40
    R = 0.25
    w = 2.0 * np.pi * 0.20   # 0.20 Hz

    xd = xc + R * np.cos(w * t)
    yd = yc + R * np.sin(w * t)

    dxd = -R * w * np.sin(w * t)
    dyd =  R * w * np.cos(w * t)

    return xd, yd, dxd, dyd


# ============================================================
# Inverse kinematics for 2R robot
# ============================================================

def inverse_kinematics_2r(x, y, p, elbow="down"):
    l1 = p["l1"]
    l2 = p["l2"]

    D = (x**2 + y**2 - l1**2 - l2**2) / (2.0 * l1 * l2)
    D = np.clip(D, -1.0, 1.0)

    if elbow == "down":
        q2 = np.arctan2(-np.sqrt(1.0 - D**2), D)
    else:
        q2 = np.arctan2(np.sqrt(1.0 - D**2), D)

    q1 = np.arctan2(y, x) - np.arctan2(l2 * np.sin(q2), l1 + l2 * np.cos(q2))

    return np.array([q1, q2])


# ============================================================
# Forward kinematics
# ============================================================

def forward_kinematics_2r(q, p):
    q1, q2 = q

    l1 = p["l1"]
    l2 = p["l2"]

    x = l1 * np.cos(q1) + l2 * np.cos(q1 + q2)
    y = l1 * np.sin(q1) + l2 * np.sin(q1 + q2)

    return np.array([x, y])


# ============================================================
# Jacobian
# ============================================================

def jacobian_2r(q, p):
    q1, q2 = q

    l1 = p["l1"]
    l2 = p["l2"]

    J = np.array([
        [
            -l1 * np.sin(q1) - l2 * np.sin(q1 + q2),
            -l2 * np.sin(q1 + q2)
        ],
        [
            l1 * np.cos(q1) + l2 * np.cos(q1 + q2),
            l2 * np.cos(q1 + q2)
        ]
    ])

    return J


# ============================================================
# Joint reference from circular trajectory
# ============================================================

def joint_reference(t, p):
    xd, yd, dxd, dyd = circular_reference(t, p)

    qd = inverse_kinematics_2r(xd, yd, p, elbow="down")

    J = jacobian_2r(qd, p)

    v_cart = np.array([dxd, dyd])

    # Joint velocity reference
    # dq_d = J^{-1} v
    dqd = np.linalg.pinv(J) @ v_cart

    return qd, dqd, np.array([xd, yd])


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
# PID controller
# ============================================================

def pid_controller(t, q, dq, integral_error, p):
    qd, dqd, pd = joint_reference(t, p)

    e = qd - q
    de = dqd - dq

    integral_error = integral_error + e * Ts
    integral_error = np.clip(integral_error, -integral_limit, integral_limit)

    tau = Kp @ e + Kd @ de + Ki @ integral_error

    return tau, integral_error, qd, dqd, pd


# ============================================================
# State-space dynamic model with PID controller
# ============================================================

def robot_dynamics_pid(t, x, p):
    """
    State vector:
        x = [q1, q2, dq1, dq2, int_e1, int_e2]
    """

    q = x[0:2]
    dq = x[2:4]
    integral_error = x[4:6]

    tau, integral_error_new, qd, dqd, pd = pid_controller(
        t, q, dq, integral_error, p
    )

    M = inertia_matrix(q, p)
    C = coriolis_matrix(q, dq, p)
    G = gravity_vector(q, p)
    F = friction_vector(dq, p)

    ddq = np.linalg.solve(M, tau - C @ dq - G - F)

    dx = np.zeros(6)
    dx[0:2] = dq
    dx[2:4] = ddq

    # Continuous approximation of integral state
    e = qd - q
    dx[4:6] = e

    return dx


# ============================================================
# Simulation parameters
# ============================================================

Ts = 0.001
Tf = 10.0
t_eval = np.arange(0.0, Tf + Ts, Ts)

# Initial condition close to the initial reference
qd0, dqd0, pd0 = joint_reference(0.0, params)

q1_0 = qd0[0]
q2_0 = qd0[1]
dq1_0 = 0.0
dq2_0 = 0.0
int_e1_0 = 0.0
int_e2_0 = 0.0

x0 = np.array([
    q1_0,
    q2_0,
    dq1_0,
    dq2_0,
    int_e1_0,
    int_e2_0
])


# ============================================================
# Numerical simulation
# ============================================================

solution = solve_ivp(
    fun=lambda t, x: robot_dynamics_pid(t, x, params),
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

q = np.vstack((q1, q2)).T
dq = np.vstack((dq1, dq2)).T

N = len(t)

qd = np.zeros((N, 2))
dqd = np.zeros((N, 2))
p_ref = np.zeros((N, 2))
p_real = np.zeros((N, 2))
tau = np.zeros((N, 2))
error_q = np.zeros((N, 2))
error_xy = np.zeros((N, 2))

integral_error_dummy = np.zeros(2)

for k in range(N):
    qd[k, :], dqd[k, :], p_ref[k, :] = joint_reference(t[k], params)
    p_real[k, :] = forward_kinematics_2r(q[k, :], params)

    error_q[k, :] = qd[k, :] - q[k, :]
    error_xy[k, :] = p_ref[k, :] - p_real[k, :]

    tau[k, :], _, _, _, _ = pid_controller(
        t[k],
        q[k, :],
        dq[k, :],
        integral_error_dummy,
        params
    )

tau1 = tau[:, 0]
tau2 = tau[:, 1]

rmse_q1 = np.sqrt(np.mean(error_q[:, 0] ** 2))
rmse_q2 = np.sqrt(np.mean(error_q[:, 1] ** 2))

rmse_x = np.sqrt(np.mean(error_xy[:, 0] ** 2))
rmse_y = np.sqrt(np.mean(error_xy[:, 1] ** 2))
rmse_xy = np.sqrt(np.mean(np.sum(error_xy**2, axis=1)))

print("============================================================")
print("2R ROBOT PID CIRCULAR TRAJECTORY TRACKING")
print("============================================================")
print(f"Sampling time              = {Ts:.6f} s")
print(f"Final time                 = {Tf:.6f} s")
print(f"RMSE q1                    = {rmse_q1:.6f} rad")
print(f"RMSE q2                    = {rmse_q2:.6f} rad")
print(f"RMSE x                     = {rmse_x:.6f} m")
print(f"RMSE y                     = {rmse_y:.6f} m")
print(f"RMSE Cartesian             = {rmse_xy:.6f} m")
print(f"Max |tau1|                 = {np.max(np.abs(tau1)):.6f} N m")
print(f"Max |tau2|                 = {np.max(np.abs(tau2)):.6f} N m")
print("============================================================")


# ============================================================
# Plots
# ============================================================

plt.figure(figsize=(6, 6))
plt.plot(p_ref[:, 0], p_ref[:, 1], "k--", linewidth=2, label="Circular reference")
plt.plot(p_real[:, 0], p_real[:, 1], linewidth=1.8, label="PID tracking")
plt.xlabel("x [m]")
plt.ylabel("y [m]")
plt.title("End-Effector Circular Trajectory Tracking")
plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


plt.figure(figsize=(10, 5))
plt.plot(t, qd[:, 0], "k--", linewidth=2, label=r"$q_{1d}(t)$")
plt.plot(t, q1, linewidth=1.5, label=r"$q_1(t)$")
plt.plot(t, qd[:, 1], "r--", linewidth=2, label=r"$q_{2d}(t)$")
plt.plot(t, q2, linewidth=1.5, label=r"$q_2(t)$")
plt.xlabel("Time [s]")
plt.ylabel("Joint position [rad]")
plt.title("Joint Position Tracking")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


plt.figure(figsize=(10, 5))
plt.plot(t, error_q[:, 0], linewidth=1.5, label=r"$e_{q1}(t)$")
plt.plot(t, error_q[:, 1], linewidth=1.5, label=r"$e_{q2}(t)$")
plt.xlabel("Time [s]")
plt.ylabel("Joint error [rad]")
plt.title("Joint Tracking Error")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


plt.figure(figsize=(10, 5))
plt.plot(t, error_xy[:, 0], linewidth=1.5, label=r"$e_x(t)$")
plt.plot(t, error_xy[:, 1], linewidth=1.5, label=r"$e_y(t)$")
plt.xlabel("Time [s]")
plt.ylabel("Cartesian error [m]")
plt.title("Cartesian Tracking Error")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


plt.figure(figsize=(10, 5))
plt.plot(t, tau1, linewidth=1.5, label=r"$\tau_1(t)$")
plt.plot(t, tau2, linewidth=1.5, label=r"$\tau_2(t)$")
plt.xlabel("Time [s]")
plt.ylabel("Torque [N m]")
plt.title("PID Control Torques")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()