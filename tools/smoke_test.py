"""Fast self-checks on the v2 plant. Run this before trusting any Monte Carlo output.

Each check asserts a property that a correct rigid-body / motor model must satisfy,
so a regression shows up here in seconds instead of as a mysterious success rate.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import lander_v2 as L

fails = []


def check(name, cond, detail=""):
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"   {detail}" if detail else ""))
    if not cond:
        fails.append(name)


print("=" * 72)
print("MOTOR MODEL (solid grain, thrust indexed by normalised burn time)")
print("=" * 72)
check("thrust is zero before ignition transient completes", L.thrust_ref(0.0) == 0.0)
check("thrust at tau=1 is zero (burnout)", L.thrust_ref(1.0) == 0.0)
check("tau table is strictly increasing", bool(np.all(np.diff(L.XI_TAB) > 0)))
check("peak thrust matches the static fire",
      abs(L.F_TAB.max() - 120.41) < 1e-9, f"{L.F_TAB.max():.2f} N")
check("burn duration matches the static fire",
      abs(L.NOMINAL_BURN_T - 2.7302) < 1e-9, f"{L.NOMINAL_BURN_T:.4f} s")
check("total impulse is the integral of the measured curve",
      abs(L.I_TOTAL - 222.17) < 0.05, f"{L.I_TOTAL:.2f} N.s")
print(f"  I_TOTAL = {L.I_TOTAL:.2f} N.s, burn duration = {L.NOMINAL_BURN_T:.2f} s, "
      f"{L.MASS_PER_IMPULSE*1e3:.4f} g propellant per N.s")


def burn_open_loop(k_cmd, imp_s=1.0, rate_s=1.0, dt=1e-4):
    """Integrate the SOLID motor at a fixed clamp setting.

    Returns delivered (axial) impulse, burn duration, and propellant consumed. The clamp
    reduces delivered impulse but changes neither the duration nor the mass consumed.
    """
    tau, t, imp, used = 0.0, 0.0, 0.0, 0.0
    f_scale = imp_s * rate_s
    tau_rate = rate_s / L.NOMINAL_BURN_T
    while tau < 1.0 and t < 60.0:
        raw = f_scale * L.thrust_ref(tau)
        imp += k_cmd * raw * dt
        used += raw * L.MASS_PER_IMPULSE * dt
        tau += tau_rate * dt
        t += dt
    return imp, t, used


print()
print("=" * 72)
print("SOLID MOTOR + THRUST-DIVERTING CLAMP")
print("=" * 72)
print(f"  {'clamp k':>8} {'axial impulse':>14} {'burn time':>11} {'propellant':>11} {'wasted':>8}")
imp_full, t_full, used_full = burn_open_loop(1.0)
for k in (1.0, 0.75, 0.50, 0.25, 0.10):
    imp, t, used = burn_open_loop(k)
    print(f"  {k:8.2f} {imp:14.2f} {t:11.3f} s {used:11.4f} "
          f"{(1-imp/imp_full)*100:7.1f} %")
check("clamping WASTES impulse (solid motor, diverted momentum is lost)",
      abs(burn_open_loop(0.5)[0] / imp_full - 0.5) < 0.02,
      f"k=0.5 delivers {burn_open_loop(0.5)[0]/imp_full*100:.1f} % of full impulse")
check("clamping does NOT extend the burn",
      abs(burn_open_loop(0.25)[1] / t_full - 1.0) < 0.01,
      f"k=0.25 burns {burn_open_loop(0.25)[1]:.3f} s vs {t_full:.3f} s")
check("propellant consumed is independent of the clamp",
      abs(burn_open_loop(0.25)[2] / used_full - 1.0) < 0.01,
      f"{burn_open_loop(0.25)[2]:.4f} vs {used_full:.4f} kg")
check("full burn consumes the whole grain",
      abs(used_full - L.M_PROP) / L.M_PROP < 0.01,
      f"{used_full:.4f} vs M_PROP {L.M_PROP} kg")
check("burn duration matches the curve", abs(t_full - L.NOMINAL_BURN_T) < 0.02,
      f"{t_full:.3f} s vs {L.NOMINAL_BURN_T:.2f} s")

print()
print("=" * 72)
print("DISPERSION SCALING (solid grain)")
print("=" * 72)
i_e, t_e, m_e = burn_open_loop(1.0, imp_s=1.10)
i_r, t_r, m_r = burn_open_loop(1.0, rate_s=1.10)
print(f"  +10 % grain energy : impulse {i_e/imp_full:6.3f}x, duration {t_e/t_full:6.3f}x")
print(f"  +10 % burn rate    : impulse {i_r/imp_full:6.3f}x, duration {t_r/t_full:6.3f}x")
check("more grain energy raises impulse at fixed duration",
      i_e / imp_full > 1.05 and abs(t_e / t_full - 1.0) < 0.01)
check("a faster-burning grain burns hotter and shorter at ~constant impulse",
      t_r / t_full < 0.95 and abs(i_r / imp_full - 1.0) < 0.02,
      f"duration {t_r/t_full:.3f}x, impulse {i_r/imp_full:.3f}x")

print()
print("=" * 72)
print("GEOMETRY / INERTIA SELF-CONSISTENCY")
print("=" * 72)
half = L.L_BODY / 2.0
check("gimbal arm inside the airframe", L.L_GIMBAL <= half + 1e-9,
      f"L_GIMBAL={L.L_GIMBAL:.2f} m, half-length={half:.2f} m")
check("CP arm inside the airframe", L.L_CP <= half + 1e-9,
      f"L_CP={L.L_CP:.2f} m")
I = L.M_INITIAL * (L.L_BODY ** 2 / 12.0 + L._CG_OFFSET ** 2)
print(f"  I_pitch at liftoff mass = {I:.4f} kg.m^2")
tau_max = 230.0 * math.sin(math.radians(L.TVC_SERVO_MAX / L.TVC_RATIO)) * L.L_GIMBAL
print(f"  max control torque = {tau_max:.2f} N.m -> {math.degrees(tau_max/I):.0f} deg/s^2")
q = 0.5 * L.RHO * 50.0 ** 2
tau_aero5 = q * L.AREA * L.C_N_ALPHA * math.sin(math.radians(5.0)) * L.L_CP
print(f"  aero torque at 50 m/s, 5 deg AoA = {tau_aero5:.3f} N.m "
      f"({tau_aero5/tau_max*100:.1f} % of authority)")
check("TVC out-authorities the aero disturbance at 5 deg AoA",
      tau_aero5 < 0.35 * tau_max)

print()
print("=" * 72)
print("PITCH DAMPING IS PHYSICALLY SCALED (not the original 10x magic constant)")
print("=" * 72)
for v in (30.0, 50.0, 70.0):
    c = 0.5 * L.RHO * v * L.AREA * L.C_N_ALPHA * L.L_CP * L.L_CP
    print(f"  |v|={v:4.0f} m/s -> damping rate {c/I:5.3f} 1/s   (original: {0.1*v:5.2f} 1/s)")
c50 = 0.5 * L.RHO * 50.0 * L.AREA * L.C_N_ALPHA * L.L_CP * L.L_CP / I
check("damping rate at 50 m/s is order 0.1-1 /s, not 5 /s", 0.02 < c50 < 1.0,
      f"{c50:.3f} 1/s")

print()
print("=" * 72)
print("SINGLE FLIGHT, EVERY STAGE (engine must actually light and land)")
print("=" * 72)
tel = np.zeros((5000, L.N_TELEM))
print(f"  {'stage':>5} {'h_ign':>7} {'h_fin':>7} {'vz':>7} {'|v_h|':>7} {'tilt':>7} "
      f"{'|om_t|':>8} {'roll':>7} {'xi':>6} {'thr_max':>8}")
for st in range(L.N_STAGES):
    # 20 m/s, not 47. The measured motor cannot attempt a 47 m/s entry from 85 m --
    # the 1.4 s igniter delay puts light-up below ground level -- so that scenario
    # tests nothing about the controller. The vehicle limit itself is asserted
    # separately below, so dropping it here does not hide it.
    r = L.fly(st, 424242, 6.0, -20.0, 2.10, 0.45, 1.05, 9.0, 1.0, 1.5, 0, 1.0, False, 1, True, tel)
    (h, vx, vy, vz, th, om, px, py, h_ign, h_cmd, xi, pout, landed, n) = r[:14]
    roll = r[21]
    vh = math.hypot(vx, vy)
    m = tel[:n]
    thr_max = m[:, 10].max() if n else 0.0
    print(f"  {st:5d} {h_ign:7.1f} {h:7.3f} {vz:7.2f} {vh:7.2f} {th:7.2f} {om:8.2f} "
          f"{roll:7.1f} {xi:6.3f} {thr_max:8.1f}")
    check(f"stage {st}: motor produced thrust", thr_max > 50.0)
    check(f"stage {st}: reached the ground", h <= L.GATE_H)
    check(f"stage {st}: burn progressed", xi > 0.05)
    check(f"stage {st}: attitude stayed bounded", th < 90.0,
          f"tilt_fin={th:.1f} deg")

print()
print("=" * 72)
print("THE MEASURED MOTOR CANNOT REACH THE OLD ENVELOPE (asserted, not assumed)")
print("=" * 72)
# The static fire replaced a 230 N / 1.75 s / 0.2 s-delay placeholder with a
# 120 N / 2.73 s / 1.4 s-delay measurement. At 47 m/s from 85 m the igniter is still
# burning when the vehicle reaches the pad. That is a VEHICLE limit, and it is
# asserted here so that a future motor change has to come past this line.
r_hi = L.fly(3, 424242, 6.0, -47.0, 2.10, 0.45, 1.05, 9.0, 1.0, 0.0,
             L.OPT_ALTIGN, 1.0, False, 1, True, tel)
print(f"  47 m/s entry from {L.H_START:.0f} m: lit at {r_hi[8]:.2f} m, "
      f"touchdown at {r_hi[3]:.1f} m/s, burn fraction used {r_hi[10]:.3f}")
check("a 47 m/s entry from 85 m is NOT survivable with this motor",
      abs(r_hi[3]) > L.GATE_VZ,
      "if this ever passes, the motor changed -- re-derive the envelope")
v_max_arrest = L.I_TOTAL / (L.M_INITIAL - 0.5 * L.M_PROP) - L.G * L.NOMINAL_BURN_T
print(f"  ideal dV available: I/m_avg - g*t_burn = {v_max_arrest:.1f} m/s")
check("the motor cannot arrest more than ~50 m/s even ideally", v_max_arrest < 50.0,
      f"{v_max_arrest:.1f} m/s")

print()
print("=" * 72)
print("COMMON RANDOM NUMBERS: identical seed => identical dispersions")
print("=" * 72)
a = L.fly(0, 999, 6.0, -22.0, 2.10, 0.45, 1.05, 9.0, 1.0, 1.5, 0, 1.0, False, 1, False,
          np.zeros((1, L.N_TELEM)))
b = L.fly(0, 999, 6.0, -22.0, 2.10, 0.45, 1.05, 9.0, 1.0, 1.5, 0, 1.0, False, 1, False,
          np.zeros((1, L.N_TELEM)))
check("same seed reproduces the flight exactly", a[:8] == b[:8])
check("roll rate stays inside the stated envelope", abs(a[21]) <= L.ROLL_RATE_MAX + 1e-9,
      f"roll = {a[21]:.1f} deg/s")
c = L.fly(0, 1000, 6.0, -22.0, 2.10, 0.45, 1.05, 9.0, 1.0, 1.5, 0, 1.0, False, 1, False,
          np.zeros((1, L.N_TELEM)))
check("different seed gives a different flight", a[:8] != c[:8])
# the ignition solve must not depend on the controller stage (same plan, same scenario)
# stages 0-3 differ only in the attitude controller, so the ignition solve must match;
# stage 4 credits drag in the tilt law and stage 5 changes the margin, so both may differ
ign = [L.fly(st, 555, 6.0, -22.0, 2.10, 0.45, 1.05, 9.0, 1.0, 1.5, 0, 1.0, False, 1, False,
             np.zeros((1, L.N_TELEM)))[9] for st in range(3)]
check("stages 0-2 share the same commanded ignition altitude",
      max(ign) - min(ign) < 1e-9, f"h_cmd = {ign[0]:.3f} m")

print()
print("=" * 72)
if fails:
    print(f"{len(fails)} CHECK(S) FAILED:")
    for f in fails:
        print(f"  - {f}")
    sys.exit(1)
print("ALL CHECKS PASSED")
