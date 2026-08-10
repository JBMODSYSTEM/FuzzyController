import os
import numpy as np
import matplotlib.pyplot as plt

from robotmanipulador import params, forward_kinematics_2r, inverse_kinematics_2r


q_true = np.array([0.60, -0.70])

x_true, y_true = forward_kinematics_2r(q_true, params)
q_rec = inverse_kinematics_2r(x_true, y_true, params, elbow="down")

error = np.linalg.norm(q_rec - q_true)

l1 = params["l1"]
l2 = params["l2"]

q1, q2 = q_true
x1 = l1 * np.cos(q1)
y1 = l1 * np.sin(q1)
x2 = x1 + l2 * np.cos(q1 + q2)
y2 = y1 + l2 * np.sin(q1 + q2)

fig, ax = plt.subplots(figsize=(6.8, 5.2))
ax.set_aspect("equal")
ax.plot([0, x1], [0, y1], color="tab:blue", linewidth=2.6, label="Eslabón 1")
ax.plot([x1, x2], [y1, y2], color="tab:orange", linewidth=2.6, label="Eslabón 2")
ax.plot(x2, y2, "o", color="tab:red", markersize=8)
ax.plot(x_true, y_true, "x", color="tab:green", markersize=8, label="Posición recuperada")
ax.set_title("Evidencia del objetivo 1: cinemática directa e inversa")
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")
ax.grid(True, alpha=0.25)
ax.set_xlim(-0.1, 1.8)
ax.set_ylim(-0.2, 1.4)
ax.legend(loc="upper right")

ax.text(
    0.02,
    0.98,
    (
        f"q_true = [{q_true[0]:.2f}, {q_true[1]:.2f}] rad\n"
        f"q_rec  = [{q_rec[0]:.2f}, {q_rec[1]:.2f}] rad\n"
        f"error = {error:.3f}"
    ),
    transform=ax.transAxes,
    fontsize=10,
    va="top",
    ha="left",
    bbox=dict(boxstyle="round", facecolor="white", alpha=0.9),
)

output_path = os.path.join(os.path.dirname(__file__), "objective1_evidence.png")
plt.tight_layout()
plt.savefig(output_path, dpi=220)
plt.close(fig)
print(output_path)
