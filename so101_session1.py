"""SO-101 arm, session 1: forward kinematics and shoulder holding torque.

Side view only (shoulder, elbow, wrist).
tip_position:    joint angles -> fingertip position
shoulder_torque: joint angles and payload -> torque the shoulder needs to hold still

Run:  python so101_session1.py
Runs the checks, then saves so101_workspace.png. Needs numpy and matplotlib.

Starter file and checks generated with Claude (AI); both functions written by Anshul Lall.
Numbers come from the SO-101 model in github.com/TheRobotStudio/SO-ARM100.
"""
import numpy as np

G = 9.81                                       # gravity, m/s^2
L1, L2, L3 = 0.1160, 0.1350, 0.1594            # link lengths, m
M1, M2, M3 = 0.103, 0.104, 0.178               # link masses, kg
C1, C2, C3 = 0.0892, 0.0981, 0.0671            # joint to centre of mass, m



def tip_position(t1, t2, t3):
    """Joint angles in DEGREES -> (across, up) of the fingertip from the shoulder, in m."""
    #  a) numpy's cos and sin want radians: np.radians(...)
    #  b) angle of each link from level: t1, then t1+t2, then t1+t2+t3
    #  c) across = sum of length*cos, up = sum of length*sin
    a1 = np.radians(t1)
    a2 = np.radians(t1 + t2)
    a3 = np.radians(t1 + t2 + t3)
    across = L1 * np.cos(a1) + L2 * np.cos(a2) + L3 * np.cos(a3)
    up = L1 * np.sin(a1) + L2 * np.sin(a2) + L3 * np.sin(a3)
    return across, up





def shoulder_torque(t1, t2, t3, payload):
    """Torque in N*m the shoulder needs to hold the arm still. payload is in kg."""
    #  torque = sum of  mass * G * (horizontal distance from the shoulder)
    #  Four masses: three links, each at its centre of mass, plus the payload at the tip.
    #  Link 2's centre of mass is at  L1*cos(angle1) + C2*cos(angle2).  Link 3 goes one further.
    a1 = np.radians(t1)
    a2 = np.radians(t1 + t2)
    a3 = np.radians(t1 + t2 + t3)
    across_1 = C1 * np.cos(a1)
    across_2 = (L1 * np.cos(a1) + C2 * np.cos(a2))
    across_3 = (L1 * np.cos(a1) + L2 * np.cos(a2) + C3 * np.cos(a3))
    across_4 = (L1 * np.cos(a1) + L2 * np.cos(a2) + L3 * np.cos(a3))
    total = (M1 * G * across_1 + M2 * G * across_2 + M3 * G * across_3 + payload * G * across_4)
    return total
# ---------- Checks: no need to edit below here ----------
def check(name, got, want, tol):
    ok = np.allclose(got, want, atol=tol)
    print(f"{'PASS' if ok else 'TRY AGAIN'}  {name}: got {np.round(got, 4)}, expected {np.round(want, 4)}")
    return ok


def main():
    try:
        ok = all([
            check("arm straight out", tip_position(0, 0, 0), (0.4104, 0.0), 1e-3),
            check("arm straight up", tip_position(90, 0, 0), (0.0, 0.4104), 1e-3),
            check("model's zero pose", tip_position(76.03, -73.82, -5.05), (0.3222, 0.1099), 1e-3),
        ])
        if not ok:
            return
        ok = all([
            check("torque, straight out, empty", shoulder_torque(0, 0, 0, 0), 0.864, 5e-3),
            check("torque, straight out, 100 g", shoulder_torque(0, 0, 0, 0.1), 1.267, 5e-3),
            check("torque, straight up", shoulder_torque(90, 0, 0, 0.1), 0.0, 5e-3),
            check("torque, bent, 100 g", shoulder_torque(60, -60, 0, 0.1), 1.004, 5e-3),
        ])
    except NotImplementedError as todo:
        print("Next:", todo)
        return
    if not ok:
        return
    import matplotlib.pyplot as plt
    rng = np.random.default_rng(0)             # random poses inside the real joint limits
    q = rng.uniform([-24, -170, -100], [176, 23, 90], (6000, 3))
    xy = np.array([tip_position(*p) for p in q])
    tq = np.array([abs(shoulder_torque(*p, 0.1)) for p in q])
    plt.figure(figsize=(7, 6))
    plt.scatter(xy[:, 0] * 1000, xy[:, 1] * 1000, c=tq, s=5, cmap="viridis")
    plt.axhline(-116.6, color="k", lw=1)       # table surface
    plt.colorbar(label="Shoulder torque with 100 g, N·m")
    plt.xlabel("Across from shoulder, mm"); plt.ylabel("Up from shoulder, mm")
    plt.title("Where the SO-101 can reach, and what it costs"); plt.axis("equal")
    plt.savefig("so101_workspace.png", dpi=150)
    print("\nAll checks pass. Saved so101_workspace.png: your first project plot.")


if __name__ == "__main__":
    main()
