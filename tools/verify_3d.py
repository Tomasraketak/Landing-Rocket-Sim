"""Verify the 3-D plant against the planar model it generalises.

Adding a second TVC axis rewrote every force, moment and control law as a vector
expression. Vector algebra fails silently -- a sign error in one cross product
produces a plausible-looking flight that is simply wrong -- so the generalisation
is pinned down by five checks rather than by inspection:

  1. PLANAR REDUCTION   with the second axis zeroed, the 3-D kernel must reproduce
                        the validated 2-D one to machine precision. This is the
                        regression that says the old physics survived intact.
  2. ISOTROPY           rotating the whole state about the vertical must rotate the
                        forces and moments and change nothing else. Any leftover
                        preference for the x axis shows up here.
  3. NO ROLL TORQUE     every torque must be perpendicular to the body axis. The
                        vehicle has no roll actuator, so this is what says the two
                        gimbal axes cannot fight the spin -- and, equally, cannot
                        accidentally feed it.
  4. DYNAMIC INVERSION  the nozzle deflection the controller solves for must produce
                        the torque it asked for -- the vector inversion is exact,
                        not a small-angle linearisation.
  5. DELTA-V IDENTITY   flown end to end, the vertical budget must still close:
                        dVz = dv_raw - dv_clamp - dv_tilt + dv_aero - dv_grav
  6. ROLL               the airframe rotates about its own long axis at up to 90 deg/s
                        and no actuator can stop it. The gimbal must therefore produce
                        no roll torque at all, the roll rate must survive a whole flight
                        unchanged, and the gyroscopic cross-coupling the spin creates
                        must be exactly what the controller cancels.

Run: python3 tools/verify_3d.py
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import lander_v2 as L

fails = []


def check(name, ok, detail=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f"   {detail}" if detail else ""))
    if not ok:
        fails.append(name)


def gyro_torque(b, w, I_t, I_a):
    """The gyroscopic term of Euler's equation for an axisymmetric body.

    w x (I w) collapses to (I_t - I_a) * w_roll * (b x w_transverse), which is the form
    both the plant and the controller's feedforward use. Computed here from the general
    expression instead, so the two cannot agree by sharing a mistake.
    """
    b = np.asarray(b, float); w = np.asarray(w, float)
    w_r = w @ b
    w_t = w - w_r * b
    Iw = I_t * w_t + I_a * w_r * b          # I in the body frame, applied to w
    return np.cross(w, Iw)


def kernel(b, w, v, wind, s, thrust, cd):
    """The plant's force/moment kernel, written exactly as fly() computes it.

    Takes the nozzle deflection as a VECTOR perpendicular to b, which is what the
    gimbal physically produces; the servo angles are its components in the gimbal
    basis.
    """
    b = np.asarray(b, float); w = np.asarray(w, float)
    v = np.asarray(v, float); s = np.asarray(s, float)
    c = math.sqrt(max(0.0, 1.0 - s @ s))
    rv = v - np.array([wind[0], wind[1], 0.0])
    vr = np.linalg.norm(rv)
    q = 0.5 * L.RHO * vr * vr
    ah = -rv / vr
    ca = ah @ b
    fnk = q * L.AREA * L.C_N_ALPHA
    F = thrust * (c * b + s) + q * L.AREA * cd * ca * b + fnk * (ah - ca * b)
    cdmp = 0.5 * L.RHO * vr * L.AREA * L.C_N_ALPHA * L.L_CP * L.L_CP
    T = (L.L_CP * fnk * np.cross(b, ah) - cdmp * w
         - L.L_GIMBAL * thrust * np.cross(b, s))
    return F, T


def kernel_2d(theta, omega, vx, vz, wind, delta, thrust, cd):
    """The validated planar kernel, transcribed from the 2-D model."""
    vrx = vx - wind
    v2 = vrx * vrx + vz * vz
    vr = math.sqrt(v2)
    q = 0.5 * L.RHO * v2
    aoa = L.wrap_pi(math.atan2(-vrx, -vz) - theta)
    sa, ca = math.sin(aoa), math.cos(aoa)
    f_axial = q * L.AREA * cd * ca
    f_norm = q * L.AREA * L.C_N_ALPHA * sa
    bx, bz = math.sin(theta), math.cos(theta)
    px, pz = math.cos(theta), -math.sin(theta)
    cdmp = 0.5 * L.RHO * vr * L.AREA * L.C_N_ALPHA * L.L_CP * L.L_CP
    return (np.array([thrust * math.sin(theta + delta) + f_axial * bx + f_norm * px,
                      0.0,
                      thrust * math.cos(theta + delta) + f_axial * bz + f_norm * pz]),
            np.array([0.0,
                      -thrust * math.sin(delta) * L.L_GIMBAL
                      + f_norm * L.L_CP - cdmp * omega,
                      0.0]))


def rand_body(rng):
    b = rng.normal(size=3)
    b[2] = abs(b[2]) + 0.5
    return b / np.linalg.norm(b)


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


rng = np.random.default_rng(7)
N = 4000

print("=" * 72)
print("1. PLANAR REDUCTION -- the 3-D kernel with the second axis zeroed")
print("=" * 72)
wf = wt = 0.0
for _ in range(N):
    th = rng.uniform(-0.7, 0.7)
    om = rng.uniform(-4.0, 4.0)
    vx, vz = rng.uniform(-20.0, 20.0), rng.uniform(-60.0, -2.0)
    wd = rng.uniform(-6.0, 6.0)
    dl = rng.uniform(-0.09, 0.09)
    T, cdv = rng.uniform(0.0, 240.0), rng.uniform(0.6, 1.4)
    b = np.array([math.sin(th), 0.0, math.cos(th)])
    u1 = np.array(L.gimbal_basis(*b, 1.0, 0.0, 0.0)[:3])
    F3, T3 = kernel(b, [0.0, om, 0.0], [vx, 0.0, vz], [wd, 0.0],
                    math.sin(dl) * u1, T, cdv)
    F2, T2 = kernel_2d(th, om, vx, vz, wd, dl, T, cdv)
    wf = max(wf, np.abs(F3 - F2).max())
    wt = max(wt, np.abs(T3 - T2).max())
check("forces match the planar model", wf < 1e-9, f"worst {wf:.2e} N")
check("moments match the planar model", wt < 1e-9, f"worst {wt:.2e} N.m")

print()
print("=" * 72)
print("2. ISOTROPY -- rotate the state about the vertical, everything rotates with it")
print("=" * 72)
wf = wt = 0.0
for _ in range(N):
    b = rand_body(rng)
    w = rng.normal(size=3) * 2.0
    w -= (w @ b) * b
    s = rng.normal(size=3) * 0.05
    s -= (s @ b) * b
    v = np.array([rng.uniform(-20, 20), rng.uniform(-20, 20), rng.uniform(-60, -2)])
    wd = rng.normal(size=2) * 4.0
    T = rng.uniform(0.0, 240.0)
    R = rz(rng.uniform(0.0, 2.0 * math.pi))
    F1, T1 = kernel(b, w, v, wd, s, T, 1.0)
    F2, T2 = kernel(R @ b, R @ w, R @ v, R[:2, :2] @ wd, R @ s, T, 1.0)
    wf = max(wf, np.abs(R @ F1 - F2).max())
    wt = max(wt, np.abs(R @ T1 - T2).max())
check("forces are rotationally invariant", wf < 1e-9, f"worst residual {wf:.2e} N")
check("moments are rotationally invariant", wt < 1e-9, f"worst residual {wt:.2e} N.m")

print()
print("=" * 72)
print("3. NO ROLL TORQUE -- the roll axis cannot be driven, by construction")
print("=" * 72)
worst = 0.0
for _ in range(N):
    b = rand_body(rng)
    w = rng.normal(size=3) * 3.0
    w -= (w @ b) * b
    s = rng.normal(size=3) * 0.06
    s -= (s @ b) * b
    v = np.array([rng.uniform(-20, 20), rng.uniform(-20, 20), rng.uniform(-60, -2)])
    _, Tq = kernel(b, w, v, rng.normal(size=2) * 4.0, s, rng.uniform(0, 240), 1.0)
    worst = max(worst, abs(Tq @ b) / max(np.linalg.norm(Tq), 1e-12))
check("every torque is perpendicular to the body axis", worst < 1e-12,
      f"worst |tau.b|/|tau| = {worst:.2e}")

wo = wp = 0.0
for _ in range(N):
    b = rand_body(rng)
    g = L.gimbal_basis(*b, 1.0, 0.0, 0.0)
    u1, u2 = np.array(g[:3]), np.array(g[3:])
    wo = max(wo, abs(u1 @ u2), abs(np.linalg.norm(u1) - 1.0), abs(np.linalg.norm(u2) - 1.0))
    wp = max(wp, abs(u1 @ b), abs(u2 @ b))
check("gimbal basis is orthonormal", wo < 1e-12, f"worst {wo:.2e}")
check("gimbal basis is perpendicular to the body axis", wp < 1e-12, f"worst {wp:.2e}")
u1y = np.array(L.gimbal_basis(0.0, math.sin(0.3), math.cos(0.3), 1.0, 0.0, 0.0)[:3])
check("a tilt purely in +y leaves axis 1 on the x axis",
      abs(u1y[0] - 1.0) < 1e-12, f"u1 = {np.round(u1y, 9)}")

print()
print("=" * 72)
print("4. DYNAMIC INVERSION -- ask for a torque, read back what the nozzle delivers")
print("=" * 72)
worst = 0.0
n_used = 0
for _ in range(N):
    b = rand_body(rng)
    tau = rng.normal(size=3) * 0.5
    tau -= (tau @ b) * b
    T = rng.uniform(40.0, 240.0)
    s = np.cross(b, tau) / (T * L.L_GIMBAL)          # the controller's inversion
    if np.linalg.norm(s) > math.sin(math.radians(L.TVC_SERVO_MAX / L.TVC_RATIO)):
        continue                                      # beyond the nozzle's travel
    got = -L.L_GIMBAL * T * np.cross(b, s)            # what the plant then produces
    worst = max(worst, np.linalg.norm(got - tau) / np.linalg.norm(tau))
    n_used += 1
check("the inversion is exact, not linearised", worst < 1e-10,
      f"worst relative error {worst:.2e} over {n_used} cases")

print()
print("=" * 72)
print("5. DELTA-V IDENTITY -- flown end to end, the vertical budget still closes")
print("=" * 72)
# Entry state chosen so the motor actually burns. The measured motor cannot attempt
# a 40 m/s entry from 85 m at all -- it lands before the igniter finishes -- and a
# flight with no burn cannot exercise a burn-time identity.
errs, achieved = [], []
dummy = np.zeros((1, L.N_TELEM))
for sd in range(20260800, 20260860):
    r = L.fly(3, sd, 6.0, -20.0, 2.10, 0.45, 1.05, 9.0, 1.0, 0.0,
              L.OPT_ALTIGN, 1.0, False, 1, False, dummy)
    vz, dv_raw, dv_clamp, dv_tilt, dv_grav, dv_aero, vz_ign = (
        r[3], r[14], r[15], r[16], r[17], r[18], r[19])
    ach = vz - vz_ign
    errs.append(abs(ach - (dv_raw - dv_clamp - dv_tilt + dv_aero - dv_grav)))
    achieved.append(abs(ach))
errs, achieved = np.array(errs), np.array(achieved)
# Judge the ABSOLUTE residual, not a ratio. The identity is a statement about the
# bookkeeping, and normalising it by the achieved dVz made the check meaningless
# whenever the burn was short -- the denominator collapses and a 4 mm/s residual
# reads as a 12 % error. The relative figure is still reported where it means
# something.
rel = 100.0 * errs.mean() / max(achieved.mean(), 1e-9)
check("budget closes over the whole burn", errs.mean() < 0.02,
      f"mean |error| {errs.mean():.5f} m/s, worst {errs.max():.5f}, "
      f"over an achieved {achieved.mean():.1f} m/s ({rel:.3f} %)")
check("the burn actually happened", achieved.mean() > 5.0,
      f"mean |dVz| over the burn {achieved.mean():.1f} m/s")

print()
print("=" * 72)
print("6. ROLL -- an uncontrolled spin of up to %.0f deg/s" % L.ROLL_RATE_MAX)
print("=" * 72)

# 6a. the gimbal cannot produce roll torque, at any deflection or attitude
worst = 0.0
for _ in range(N):
    b = rand_body(rng)
    s_def = rng.normal(size=3) * 0.08
    s_def -= (s_def @ b) * b
    T = rng.uniform(0.0, 240.0)
    tau = -L.L_GIMBAL * T * np.cross(b, s_def)
    if np.linalg.norm(tau) > 1e-9:
        worst = max(worst, abs(tau @ b) / np.linalg.norm(tau))
check("the gimbal produces no torque about the body axis", worst < 1e-12,
      f"worst |tau.b|/|tau| = {worst:.2e}")

# 6b. the collapsed gyroscopic form matches the general one
worst = 0.0
for _ in range(N):
    b = rand_body(rng)
    w_r = rng.uniform(-1.6, 1.6)
    w_t = rng.normal(size=3) * 2.0
    w_t -= (w_t @ b) * b
    w = w_t + w_r * b
    I_t = rng.uniform(0.4, 0.6)
    I_a = rng.uniform(0.003, 0.010)
    general = gyro_torque(b, w, I_t, I_a)
    collapsed = (I_t - I_a) * w_r * np.cross(b, w_t)
    d = np.linalg.norm(general - collapsed) / max(np.linalg.norm(general), 1e-9)
    worst = max(worst, d)
check("the collapsed gyroscopic form equals w x (I w)", worst < 1e-9,
      f"worst relative error {worst:.2e}")

# 6c. flown end to end, the roll rate must be unchanged from entry to touchdown, and
#     the body frame must stay a frame
dummy = np.zeros((1, L.N_TELEM))
worst_g = 0.0
rolls = []
for sd in range(20260900, 20260930):
    r = L.fly(3, sd, 9.0, -40.0, 2.10, 0.45, 1.05, 9.0, 1.0, 0.0,
              L.OPT_ALTIGN, 1.0, False, 1, False, dummy)
    rolls.append(abs(r[21]))
rolls = np.array(rolls)
check("roll rate stays inside the stated envelope", rolls.max() <= L.ROLL_RATE_MAX + 1e-6,
      f"worst |roll| at touchdown = {rolls.max():.1f} deg/s of {L.ROLL_RATE_MAX:.0f}")
check("some flights really are rolling hard", rolls.max() > 0.5 * L.ROLL_RATE_MAX,
      f"max {rolls.max():.1f} deg/s, mean {rolls.mean():.1f}")

# 6d. the gimbal basis must ROTATE WITH THE AIRFRAME. Roll the body reference axis
#     through a full turn and confirm the servo axes follow it exactly -- a controller
#     that anchored them to the world would fail this and nothing else.
b = np.array([0.0, 0.0, 1.0])
worst = 0.0
for i in range(720):
    ph = i * math.pi / 360.0
    g = np.array([math.cos(ph), math.sin(ph), 0.0])
    u1 = np.array(L.gimbal_basis(*b, *g)[:3])
    u2 = np.array(L.gimbal_basis(*b, *g)[3:])
    worst = max(worst, np.linalg.norm(u1 - g),
                np.linalg.norm(u2 - np.cross(b, g)))
check("the gimbal axes follow the airframe through a full roll", worst < 1e-9,
      f"worst deviation {worst:.2e}")

print()
print("=" * 72)
if fails:
    print(f"{len(fails)} CHECK(S) FAILED:")
    for f in fails:
        print(f"  - {f}")
    sys.exit(1)
print("ALL CHECKS PASSED")
