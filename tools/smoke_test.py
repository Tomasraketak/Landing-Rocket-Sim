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
print("MOTOR MODEL (thrust indexed by burned propellant fraction)")
print("=" * 72)
check("thrust at xi=0 is the ignition thrust, not zero",
      L.thrust_ref(0.0) > 100.0, f"thrust_ref(0) = {L.thrust_ref(0.0):.1f} N")
check("thrust at xi=1 is zero", L.thrust_ref(1.0) == 0.0)
check("xi table is strictly increasing", bool(np.all(np.diff(L.XI_TAB) > 0)))
check("peak thrust preserved from the curve",
      abs(L.F_TAB.max() - 230.0) < 1e-9, f"{L.F_TAB.max():.1f} N")
print(f"  I_TOTAL = {L.I_TOTAL:.2f} N.s, VE_NOM = {L.VE_NOM:.1f} m/s "
      f"(Isp = {L.VE_NOM/9.81:.1f} s)")


def burn_open_loop(k_cmd, isp_s=1.0, flev_s=1.0, dt=1e-4):
    """Integrate the motor alone at a fixed throttle and report impulse + duration."""
    xi, t, imp = 0.0, 0.0, 0.0
    ve = L.VE_NOM * isp_s
    while xi < 1.0 and t < 60.0:
        thrust = flev_s * k_cmd * L.thrust_ref(xi)
        if thrust <= 0.0:
            break
        imp += thrust * dt
        xi += (thrust / ve * dt) / L.M_PROP
        t += dt
    return imp, t


print()
print("=" * 72)
print("PROPELLANT BUDGET IS CONSERVED UNDER THROTTLING")
print("=" * 72)
print(f"  {'throttle':>9} {'impulse':>10} {'burn time':>11} {'vs nominal':>11}")
imp_full, t_full = burn_open_loop(1.0)
for k in (1.0, 0.75, 0.50, 0.25, 0.10):
    imp, t = burn_open_loop(k)
    print(f"  {k:9.2f} {imp:10.2f} {t:11.3f} s {imp/imp_full:10.4f}")
check("total impulse independent of throttle history (within 0.5 %)",
      all(abs(burn_open_loop(k)[0] / imp_full - 1.0) < 0.005
          for k in (0.75, 0.5, 0.25)))
check("part throttle extends the burn (impulse clock, not wall clock)",
      burn_open_loop(0.5)[1] > 1.7 * t_full,
      f"k=0.5 burns {burn_open_loop(0.5)[1]:.2f} s vs {t_full:.2f} s at full")
_span = L.XI_TAB.shape[0]
_t_expect = L._CURVE[-2, 0] - L._CURVE[1, 0]   # curve span minus the stripped end points
check("full-throttle burn time matches the curve span",
      abs(t_full - _t_expect) < 0.05, f"{t_full:.3f} s vs curve span {_t_expect:.3f} s")
check("delivered impulse matches ve * M_PROP",
      abs(imp_full - L.VE_NOM * L.M_PROP) / imp_full < 0.005,
      f"{imp_full:.2f} vs {L.VE_NOM*L.M_PROP:.2f} N.s")

print()
print("=" * 72)
print("DISPERSION SCALING")
print("=" * 72)
i_hi, t_hi = burn_open_loop(1.0, isp_s=1.10)
i_lo, t_lo = burn_open_loop(1.0, flev_s=1.10)
print(f"  +10 % Isp    : impulse {i_hi/imp_full:6.3f}x, duration {t_hi/t_full:6.3f}x")
print(f"  +10 % thrust : impulse {i_lo/imp_full:6.3f}x, duration {t_lo/t_full:6.3f}x")
check("higher Isp raises total impulse", i_hi / imp_full > 1.05)
check("higher thrust level shortens the burn at fixed propellant",
      t_lo / t_full < 0.96, f"{t_lo/t_full:.3f}x")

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
tel = np.zeros((5000, 12))
print(f"  {'stage':>5} {'h_ign':>7} {'h_fin':>7} {'vz':>7} {'vx':>7} {'theta':>7} "
      f"{'omega':>8} {'xi':>6} {'thr_max':>8}")
for st in range(L.N_STAGES):
    r = L.fly(st, 424242, 9.0, -47.0, 2.10, 0.45, 1.05, 9.0, 1.0, 1.5, 0, 1.0, False, 1, True, tel)
    (h, vx, vz, th, om, px, h_ign, h_cmd, xi, pout, landed, n) = r
    m = tel[:n]
    thr_max = m[:, 8].max() if n else 0.0
    print(f"  {st:5d} {h_ign:7.1f} {h:7.3f} {vz:7.2f} {vx:7.2f} {th:7.2f} {om:8.2f} "
          f"{xi:6.3f} {thr_max:8.1f}")
    check(f"stage {st}: motor produced thrust", thr_max > 50.0)
    check(f"stage {st}: reached the ground", h <= L.GATE_H)
    check(f"stage {st}: consumed some propellant", xi > 0.05)
    check(f"stage {st}: attitude stayed bounded", abs(th) < 90.0,
          f"theta_fin={th:.1f} deg")

print()
print("=" * 72)
print("COMMON RANDOM NUMBERS: identical seed => identical dispersions")
print("=" * 72)
a = L.fly(0, 999, 6.0, -41.0, 2.10, 0.45, 1.05, 9.0, 1.0, 1.5, 0, 1.0, False, 1, False,
          np.zeros((1, 12)))
b = L.fly(0, 999, 6.0, -41.0, 2.10, 0.45, 1.05, 9.0, 1.0, 1.5, 0, 1.0, False, 1, False,
          np.zeros((1, 12)))
check("same seed reproduces the flight exactly", a[:6] == b[:6])
c = L.fly(0, 1000, 6.0, -41.0, 2.10, 0.45, 1.05, 9.0, 1.0, 1.5, 0, 1.0, False, 1, False,
          np.zeros((1, 12)))
check("different seed gives a different flight", a[:6] != c[:6])
# the ignition solve must not depend on the controller stage (same plan, same scenario)
# stages 0-3 differ only in the attitude controller, so the ignition solve must match;
# stage 4 credits drag in the tilt law and stage 5 changes the margin, so both may differ
ign = [L.fly(st, 555, 6.0, -41.0, 2.10, 0.45, 1.05, 9.0, 1.0, 1.5, 0, 1.0, False, 1, False,
             np.zeros((1, 12)))[7] for st in range(3)]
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
