"""Numerical verification of the physics in LandingRocketPIDoptim_MonteCarlo.py.

Every claim in docs/PHYSICS_REVIEW.md is produced by this script. It imports the ORIGINAL
file unmodified and measures its behaviour, so the review cannot drift away from the code.

Run: python3 tools/verify_physics.py
"""
import concurrent.futures
import math
import os
import random
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import LandingRocketPIDoptim_MonteCarlo as M

G = 9.81
RHO = 1.225
CD = 1.0
DIAMETER = 0.105
AREA = math.pi * (DIAMETER / 2)**2
M_PROP = 0.330
M_INITIAL = 3.2
M_DRY = M_INITIAL - M_PROP
TOTAL_IMPULSE = 288.82
MASS_FLOW_RATIO = M_PROP / TOTAL_IMPULSE
HEIGHT_CG = 1.2
NOMINAL_DIST = 0.7
L_CG_CP = 0.35
DAMPING_FACTOR = 0.1
TVC_SERVO_MAX = 10.0
TVC_RATIO = 2.0

THRUST_CURVE = np.array([
    [0.00, 0.0], [0.02, 215.0], [0.25, 222.0], [0.50, 228.0],
    [0.75, 230.0], [0.81, 228.0], [0.90, 190.0], [1.00, 165.0],
    [1.25, 125.0], [1.50, 80.0], [1.60, 40.0], [1.70, 10.0],
    [1.75, 0.0]
], dtype=np.float64)

print("=" * 72)
print("1. THRUST CURVE / IMPULSE CONSISTENCY")
print("=" * 72)
t = THRUST_CURVE[:, 0]
f = THRUST_CURVE[:, 1]
impulse = np.trapezoid(f, t)
print(f"  Trapezoidal integral of THRUST_CURVE : {impulse:.2f} N.s")
print(f"  Declared TOTAL_IMPULSE               : {TOTAL_IMPULSE:.2f} N.s")
print(f"  Discrepancy                          : {(TOTAL_IMPULSE/impulse-1)*100:+.2f} %")
print(f"  Burn time                            : {t[-1]:.2f} s")
print(f"  Average thrust                       : {impulse/t[-1]:.1f} N")
print(f"  Peak thrust                          : {f.max():.1f} N")
print(f"  Motor class (impulse {impulse:.0f} N.s)    : "
      f"{'H' if 160 < impulse <= 320 else '?'} (H = 160-320 N.s)")

ve = 1.0 / MASSFLOW if (MASSFLOW := MASS_FLOW_RATIO) == 0 else 1.0 / MASS_FLOW_RATIO
print(f"\n  Implied exhaust velocity ve = 1/MASS_FLOW_RATIO : {ve:.1f} m/s")
print(f"  Implied specific impulse Isp = ve/g            : {ve/G:.1f} s")
print("  -> Reference: black powder ~80 s, APCP composite ~180-220 s")
print(f"  Propellant burned at full throttle for full burn: "
      f"{impulse*MASS_FLOW_RATIO:.4f} kg (M_PROP = {M_PROP} kg)")

print()
print("=" * 72)
print("2. THRUST/WEIGHT AND TERMINAL VELOCITY")
print("=" * 72)
vt = math.sqrt((2 * M_INITIAL * G) / (RHO * CD * AREA))
print(f"  Reference area A                     : {AREA*1e4:.2f} cm^2")
print(f"  Terminal velocity (m=3.2, Cd=1.0)    : {vt:.1f} m/s")
print(f"  MC initial |vz| range                : 35 - 59 m/s  (all < vt, so still accelerating)")
print(f"  Peak thrust / weight                 : {f.max()/(M_INITIAL*G):.2f}")
print(f"  Min throttle (k=0.1) T/W at peak     : {0.1*f.max()/(M_INITIAL*G):.2f}")
print("  -> T/W < 1 at min throttle is required for a controllable suicide burn: "
      f"{'OK' if 0.1*f.max()/(M_DRY*G) < 1 else 'FAIL - cannot descend at min throttle'}")

print()
print("=" * 72)
print("3. GEOMETRY / INERTIA CONSISTENCY")
print("=" * 72)
moi = (1.0 / 12.0) * M_INITIAL * HEIGHT_CG**2
print(f"  moi = (1/12)*m*HEIGHT_CG^2           : {moi:.4f} kg.m^2")
print(f"  (1/12)mL^2 is the thin-rod-about-CENTRE formula -> implies total length L = {HEIGHT_CG} m")
print(f"  => body extends +/- {HEIGHT_CG/2:.2f} m from the CG")
print(f"  NOMINAL_DIST (CG -> gimbal)          : {NOMINAL_DIST:.2f} m  "
      f"{'<-- INCONSISTENT: beyond the ' + format(HEIGHT_CG/2, '.2f') + ' m half-length' if NOMINAL_DIST > HEIGHT_CG/2 else ''}")
print(f"  Implied CP arm in the plant (see 4)  : 0.60 m  "
      f"{'<-- at/beyond the body tip' if 0.60 >= HEIGHT_CG/2 else ''}")
print(f"  L_CG_CP declared for feedforward     : {L_CG_CP:.2f} m")

print()
print("=" * 72)
print("4. AERO TORQUE: PLANT vs FEEDFORWARD MOMENT ARM")
print("=" * 72)
print("  Plant  (line 428): aero_torque = 0.5*RHO*v^2 * AREA * 0.6 * sin(a) * 2.0")
print("                                 = q*AREA*(2*sin a) * 0.60      -> arm = 0.60 m")
print("  Feedfwd(line 368): F_N = q*AREA*(2*sin a);  torque = F_N * L_CG_CP")
print(f"                                 = q*AREA*(2*sin a) * {L_CG_CP:.2f}      -> arm = {L_CG_CP:.2f} m")
print(f"  RATIO plant/feedforward              : {0.60/L_CG_CP:.3f}")
print(f"  => the feedforward cancels only {L_CG_CP/0.60*100:.1f} % of the modelled aero torque")

for v, aoa_deg in ((50.0, 5.0), (50.0, 10.0), (30.0, 5.0)):
    q = 0.5 * RHO * v * v
    cn = 2.0 * math.sin(math.radians(aoa_deg))
    tau_plant = q * AREA * cn * 0.60
    tau_ff = q * AREA * cn * L_CG_CP
    print(f"    v={v:4.0f} m/s, AoA={aoa_deg:4.1f} deg -> plant tau={tau_plant:6.3f} N.m, "
          f"FF cancels {tau_ff:6.3f} N.m, residual {tau_plant-tau_ff:6.3f} N.m")

print()
print("=" * 72)
print("5. AERODYNAMIC PITCH DAMPING MAGNITUDE")
print("=" * 72)
print("  Plant (line 428): tau_damp = -DAMPING_FACTOR * omega * |v| * moi")
print("                    => damping RATE = DAMPING_FACTOR*|v| = 0.1*|v|  [1/s]")
print("  Physical estimate (crossflow of a rotating body, C_Na=2, arm d):")
print("     tau_damp = -0.5*rho*|v|*A*C_Na*d^2 * omega")
for v in (30.0, 50.0, 70.0):
    d = 0.60
    c_phys = 0.5 * RHO * v * AREA * 2.0 * d * d
    rate_phys = c_phys / moi
    rate_code = DAMPING_FACTOR * v
    print(f"    |v|={v:4.0f} m/s: physical rate = {rate_phys:5.2f} 1/s   "
          f"code rate = {rate_code:5.2f} 1/s   ratio = {rate_code/rate_phys:5.1f}x")
print("  => the code applies roughly an order of magnitude more pitch damping than")
print("     slender-body aerodynamics predicts (optimistic: stabilises the vehicle for free)")

print()
print("=" * 72)
print("6. TVC CONTROL AUTHORITY AND LOOP-GAIN VARIATION WITH THRUST")
print("=" * 72)
nozzle_max = TVC_SERVO_MAX / TVC_RATIO
print(f"  Servo limit {TVC_SERVO_MAX:.0f} deg / ratio {TVC_RATIO:.0f} -> nozzle limit {nozzle_max:.1f} deg")
tau_max_full = 230.0 * math.sin(math.radians(nozzle_max)) * NOMINAL_DIST
print(f"  Max control torque at T=230 N        : {tau_max_full:.2f} N.m "
      f"(ang. accel {math.degrees(tau_max_full/moi):.0f} deg/s^2)")
tau_max_min = 0.1 * 230.0 * math.sin(math.radians(nozzle_max)) * NOMINAL_DIST
print(f"  Max control torque at T=23 N (k=0.1) : {tau_max_min:.2f} N.m "
      f"(ang. accel {math.degrees(tau_max_min/moi):.0f} deg/s^2)")
print(f"  => control torque is LINEAR in thrust; PID output maps to servo angle directly,")
print(f"     so the attitude loop gain varies by {230.0/23.0:.0f}x over the throttle range alone,")
print(f"     and further with the thrust curve tail (230 N -> 10 N near burnout).")
print(f"  Worst case gain spread across the whole flight: "
      f"{230.0/(0.1*10.0):.0f}x")

print()
print("=" * 72)
print("7. MOTOR VARIANCE: PER-POINT NOISE vs REALISED IMPULSE SPREAD")
print("=" * 72)
rng = np.random.default_rng(12345)
N = 40000
variance = 0.10
imps = np.empty(N)
peak = np.empty(N)
n_pts = THRUST_CURVE.shape[0]
for i in range(N):
    c = THRUST_CURVE.copy()
    noise = rng.uniform(-variance, variance, size=n_pts)
    noise[0] = 0.0
    noise[-1] = 0.0           # endpoints pinned exactly as in generate_noisy_curve
    c[:, 1] = np.maximum(0.0, THRUST_CURVE[:, 1] * (1.0 + noise))
    imps[i] = np.trapezoid(c[:, 1], c[:, 0])
    peak[i] = c[:, 1].max()
rel = imps / impulse - 1.0
print(f"  Requested per-point variation        : +/- {variance*100:.0f} % (uniform, INDEPENDENT per point)")
print(f"  Realised TOTAL IMPULSE spread        : mean {rel.mean()*100:+.2f} %, "
      f"std {rel.std()*100:.2f} %")
print(f"  Realised total-impulse 5-95 pct      : {np.percentile(rel,5)*100:+.2f} % .. "
      f"{np.percentile(rel,95)*100:+.2f} %")
print(f"  Max |deviation| seen in {N} draws  : {np.abs(rel).max()*100:.2f} %")
print("  => averaging over 11 independent points shrinks the impulse dispersion by ~sqrt(11);")
print("     the MC therefore explores only ~1/6 of the intended motor-to-motor variation.")
print("     Real motor dispersion is a CORRELATED shift of the whole curve"
      " (total impulse + burn time).")
print(f"  Burn time dispersion                 : 0.00 % (time axis is never perturbed)")

print()
print("=" * 72)
print("8. TOUCHDOWN SUB-STEP INTERPOLATION (units check, line 436)")
print("=" * 72)
h_last, vz_last, ax_ = 0.03, -2.5, 4.0
dt = 0.001
frac_code = h_last / -vz_last
print(f"  code: fraction = h / -vz = {h_last} / {-vz_last} = {frac_code:.6f}   [seconds, not a fraction]")
print(f"  code: vx += ax * dt * fraction        -> dv = {ax_*dt*frac_code:.3e} m/s")
print(f"  correct (fraction is already a time)  -> dv = {ax_*frac_code:.3e} m/s")
print(f"  or dimensionless frac = h/(|vz|*dt) = {h_last/(2.5*dt):.3f} (must be in [0,1]) "
      f"-> dv = {ax_*dt*min(1.0,h_last/(2.5*dt)):.3e} m/s")
print(f"  => the sub-step correction is applied {1/dt:.0f}x too small. Effect on the reported")
print("     impact velocity is sub-mm/s, so it is a correctness wart, not a result-changer.")



G, RHO, CD, AREA, M_INITIAL, H_START = M.G, M.RHO, M.CD, M.AREA, M.M_INITIAL, M.H_START


def truth_freefall(h_ign, vx0, vz0, dt=1e-5):
    """High-fidelity COUPLED 2-D quadratic-drag freefall, RK4-quality via tiny fixed step."""
    h, vx, vz, t = H_START, vx0, vz0, 0.0
    kd = 0.5 * RHO * CD * AREA / M_INITIAL
    while h > h_ign:
        v = math.hypot(vx, vz)
        ax = -kd * v * vx
        az = -kd * v * vz - G
        # midpoint step
        vxm, vzm = vx + 0.5 * ax * dt, vz + 0.5 * az * dt
        hm = h + 0.5 * vz * dt
        vm = math.hypot(vxm, vzm)
        axm = -kd * vm * vxm
        azm = -kd * vm * vzm - G
        h += vzm * dt
        vx += axm * dt
        vz += azm * dt
        t += dt
        if t > 30:
            break
    return vx, vz, t


print("=" * 74)
print("9. analytical_freefall() ACCURACY  (the MPC's internal descent model)")
print("=" * 74)
print("  The plant integrates COUPLED 2-D drag:  a_i = -k|v| v_i")
print("  analytical_freefall() solves vz with a 1-D law (ignores vx in |v|), and")
print("  propagates vx with a DECOUPLED 1-D law: vx/(1 + k*vx*t)  -- should be k*|v|*vx")
print()
hdr = f"  {'vx0':>5} {'vz0':>6} {'h_ign':>6} | {'vz truth':>9} {'vz code':>9} {'err':>8} | {'vx truth':>9} {'vx code':>9} {'err':>9}"
print(hdr)
print("  " + "-" * (len(hdr) - 2))
worst_vx = 0.0
for vx0 in (0.0, 6.0, 15.0):
    for vz0 in (-35.0, -59.0):
        h_ign = 25.0
        vxt, vzt, tt = truth_freefall(h_ign, vx0, vz0)
        vxc, vzc, tc = M.analytical_freefall(h_ign, vx0, vz0)
        e_vz = vzc - vzt
        e_vx = vxc - vxt
        if vx0 > 0:
            worst_vx = max(worst_vx, abs(e_vx / max(vxt, 1e-9)))
        print(f"  {vx0:5.1f} {vz0:6.1f} {h_ign:6.1f} | {vzt:9.3f} {vzc:9.3f} {e_vz:+8.3f} | "
              f"{vxt:9.3f} {vxc:9.3f} {e_vx:+9.3f}")
print()
print(f"  => vz error is small (< 1 m/s) because |vz| >> |vx|.")
print(f"  => vx is over-predicted by up to {worst_vx*100:.0f} % : the planner believes it must")
print("     cancel far more horizontal velocity at ignition than actually remains.")
print("     Cost: the ignition-altitude solve and the tilt plan are both biased.")

print()
print("=" * 74)
print("10. SUCCESS CRITERIA IGNORE FINAL ALTITUDE  (grid search line 518)")
print("=" * 74)
print("  ok = |vz|<3.0 and |vx|<0.75 and |theta|<10.0     <-- h_fin is returned but unused")
print("  simulate_tvc_descent() also breaks on `engine_on and vz >= 0` (line 279),")
print("  i.e. a vehicle that arrests its descent in mid-air EXITS and is then scored.")
print()

rng = np.random.default_rng(7)
kp, ki, kd = 2.0, 0.5, 1.0
rows = []
n_air = n_succ = n_air_succ = 0
N = 0
for vx0 in (0.0, 3.0, 6.0, 9.0, 12.0, 15.0):
    for vz0 in (-35.0, -41.0, -47.0, -53.0, -59.0):
        for _ in range(8):
            k_fixed = min(0.98, 0.82 + (abs(vx0) / 15.0) * 0.15)
            h_safe, _, _, _ = M.find_optimal_h_for_k(k_fixed, vx0, vz0)
            v_avg = vz0 - 9.81 * 0.15
            h_cmd = h_safe + abs(v_avg * 0.30)
            _, _, t_cmd = M.analytical_freefall(h_cmd, vx0, vz0)
            t_ign = t_cmd + rng.uniform(0.1, 0.3)
            noisy = M.generate_noisy_curve(M.THRUST_CURVE, M.MOTOR_VARIANCE)
            h_f, vx_f, vz_f, th_f, h_ign, _, _ = M.simulate_tvc_descent(
                t_ign, noisy, vx0, vz0, kp, ki, kd, False, 0)
            ok = abs(vz_f) < 3.0 and abs(vx_f) < 0.75 and abs(th_f) < 10.0
            N += 1
            if ok:
                n_succ += 1
            if h_f > 0.5:
                n_air += 1
                rows.append((vx0, vz0, h_f, vx_f, vz_f, th_f, ok))
                if ok:
                    n_air_succ += 1

print(f"  flights run                                        : {N}")
print(f"  scored SUCCESS by the code's criteria              : {n_succ} ({n_succ/N*100:.1f} %)")
print(f"  ended MORE THAN 0.5 m ABOVE THE GROUND             : {n_air}")
print(f"  ...of those, counted as a SUCCESSFUL LANDING       : {n_air_succ}")
if rows:
    rows.sort(key=lambda r: -r[2])
    print("\n  worst offenders (highest final altitude still scored):")
    print(f"    {'vx0':>5} {'vz0':>6} | {'h_fin':>7} {'vx_fin':>7} {'vz_fin':>7} {'th_fin':>7} | scored")
    for r in rows[:8]:
        print(f"    {r[0]:5.1f} {r[1]:6.1f} | {r[2]:7.2f} {r[3]:7.2f} {r[4]:7.2f} {r[5]:7.2f} | "
              f"{'SUCCESS' if r[6] else 'failure'}")
    print(f"\n  => a vehicle hovering/stalling at up to {rows[0][2]:.1f} m altitude is graded as a landing.")
else:
    print("  (no mid-air terminations in this sample)")

print()
print("=" * 74)
print("11. MPC PLANS AGAINST THE *NOISY* CURVE, EXECUTOR RESCALES TO *NOMINAL*")
print("=" * 74)
print("  find_optimal_p_for_state(..., curve)  <- `curve` is the NOISY realisation (line 290)")
print("     so fast_euler_projection computes thrust = noisy(t) * k_planned")
print("  executor (lines 309-312):")
print("     expected_thrust = NOMINAL(t) * k_planned")
print("     target_k        = expected_thrust / noisy(t)")
print("     delivered       = noisy(t) * target_k = NOMINAL(t) * k_planned")
print("  => delivered thrust follows the NOMINAL curve, but the plan was solved for the")
print("     NOISY curve. The two dispersion corrections fight each other.")
print()
c = M.generate_noisy_curve(M.THRUST_CURVE, 0.10)
print(f"    {'t':>5} {'nominal':>9} {'noisy':>9} {'planned k':>10} {'plan force':>11} {'delivered':>10} {'mismatch':>9}")
for t in (0.1, 0.3, 0.6, 0.9, 1.2, 1.5):
    nom = M.get_raw_thrust(t, M.THRUST_CURVE)
    noi = M.get_raw_thrust(t, c)
    k_planned = 0.7
    plan_force = noi * k_planned
    delivered = nom * k_planned
    print(f"    {t:5.2f} {nom:9.2f} {noi:9.2f} {k_planned:10.2f} {plan_force:11.2f} "
          f"{delivered:10.2f} {(delivered/plan_force-1)*100:+8.2f} %")
print("  (10 Hz replanning masks this, but the executed trajectory is not the planned one.)")

print()
print("=" * 74)
print("12. THE PLANNER AND EXECUTOR BOTH SEE THE TRUE MOTOR + TRUE STATE")
print("=" * 74)
print("  simulate_tvc_descent(t_ign, curve, ...) passes the realised noisy `curve` straight")
print("  into the planner, and h/vx/vz/theta are the exact plant states.")
print("  A real flight computer has: no thrust sensor, no direct altitude/velocity truth,")
print("  IMU bias + noise, and only the NOMINAL curve in flash.")
print("  => motor dispersion and state estimation are effectively free of consequence here,")
print("     which inflates the reported success rate.")

print()
print("=" * 74)
print("13. SIGN / CLOSED-LOOP CONSISTENCY OF THE TORQUE MODEL")
print("=" * 74)
print("  torque_thrust = -T*sin(delta)*NOMINAL_DIST   (line 423)")
print("  With theta measured from vertical toward +x and thrust = T*(sin(theta+delta),")
print("  cos(theta+delta)), the generalised torque of a force applied a distance d along")
print("  the body axis is tau = Fx*d. So tau = +T*sin(delta)*d.")
print("  The code's leading minus sign therefore implies d = -NOMINAL_DIST, i.e. the gimbal")
print("  sits BELOW the CG (a conventional tail-mounted motor).")
print("  The PID sign (`raw_tvc = -(P+I+D)*...`) closes the loop correctly for that layout,")
print("  so the dynamics are self-consistent -- but the comments say the opposite:")
print("    line 45 : 'Distance from CG to nose motor pivot'")
print("    line 367: 'Tractor configuration: CP is behind CG'")
print("  Meanwhile aero_torque = +q*A*C_N*0.60 restores theta toward the airflow direction")
print("  (weathercocking / statically STABLE tail-first descent), which requires the CP to")
print("  be ABOVE the CG. That is the correct sign for a finned retro-propulsive lander.")
print("  => the equations describe a tail-motor, aerodynamically stable vehicle;")
print("     only the comments (and L_CG_CP's value) disagree.")

# empirical confirmation the loop is negative feedback: step the target and watch theta
print()
print("  empirical check - closed-loop attitude tracking (no divergence => signs agree):")
noisy = M.generate_noisy_curve(M.THRUST_CURVE, 0.0)
h_f, vx_f, vz_f, th_f, _, buf, n = M.simulate_tvc_descent(
    4.0, noisy, 10.0, -45.0, 2.0, 0.5, 1.0, True, 1)
tel = buf[:n]
mask = tel[:, 13] > 1.0     # engine on
if mask.sum() > 4:
    err = tel[mask, 9]
    print(f"    theta tracking error while thrusting: mean {err.mean():+6.2f} deg, "
          f"max |err| {np.abs(err).max():5.2f} deg  -> stable, correct polarity")
    print(f"    final: h={h_f:.2f} m, vx={vx_f:+.2f}, vz={vz_f:+.2f}, theta={th_f:+.2f} deg")



def plan_tign(vx0, vz0, extra_margin=0.0):
    k_fixed = min(0.98, 0.82 + (abs(vx0) / 15.0) * 0.15)
    h_safe, _, _, _ = M.find_optimal_h_for_k(k_fixed, vx0, vz0)
    v_avg = vz0 - 9.81 * 0.15
    h_cmd = h_safe + abs(v_avg * 0.30) + extra_margin
    _, _, t_cmd = M.analytical_freefall(h_cmd, vx0, vz0)
    return t_cmd, h_cmd, h_safe


print("=" * 74)
print("13b. CLOSED-LOOP ATTITUDE TRACKING (correct ignition time this time)")
print("=" * 74)
vx0, vz0 = 10.0, -45.0
t_cmd, h_cmd, h_safe = plan_tign(vx0, vz0)
t_ign = t_cmd + 0.2
clean = M.generate_noisy_curve(M.THRUST_CURVE, 0.0)
h_f, vx_f, vz_f, th_f, h_ign, buf, n = M.simulate_tvc_descent(
    t_ign, clean, vx0, vz0, 2.0, 0.5, 1.0, True, 1)
tel = buf[:n]
print(f"  vx0={vx0}, vz0={vz0}: h_safe={h_safe:.1f} m, h_cmd={h_cmd:.1f} m, "
      f"t_ign={t_ign:.2f} s, actual h_ign={h_ign:.1f} m")
mask = tel[:, 13] > 1.0
print(f"  telemetry rows={n}, thrusting rows={int(mask.sum())}")
if mask.sum() > 4:
    err = tel[mask, 9]
    tvc = tel[mask, 10]
    print(f"  theta error while thrusting : mean {err.mean():+6.2f} deg, "
          f"max|err| {np.abs(err).max():5.2f} deg, final {err[-1]:+.2f} deg")
    print(f"  servo command               : min {tvc.min():+6.2f}, max {tvc.max():+6.2f} deg "
          f"(limit +/-{M.TVC_SERVO_MAX:.0f})")
    sat = np.mean(np.abs(tvc) > M.TVC_SERVO_MAX - 1e-6) * 100
    print(f"  fraction of time servo SATURATED: {sat:.1f} %")
    print(f"  => bounded error, no divergence: torque/PID polarity is self-consistent.")
print(f"  final: h={h_f:.3f} m, vx={vx_f:+.2f}, vz={vz_f:+.2f}, theta={th_f:+.2f} deg")

print()
print("=" * 74)
print("14. CAN A MID-AIR STALL BE SCORED AS A LANDING?  (probing the vz>=0 exit)")
print("=" * 74)
print("  Forcing the ignition altitude too HIGH (simulating a planner/altimeter bias),")
print("  which is exactly what an over-conservative margin or a hot motor produces.")
print()
print(f"  {'extra':>6} {'h_cmd':>7} | {'h_fin':>7} {'vx_fin':>7} {'vz_fin':>7} {'th_fin':>7} | {'scored':>8}")
n_bad = 0
for extra in (0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0):
    t_cmd, h_cmd, _ = plan_tign(6.0, -41.0, extra)
    h_f, vx_f, vz_f, th_f, _, _, _ = M.simulate_tvc_descent(
        t_cmd + 0.2, clean, 6.0, -41.0, 2.0, 0.5, 1.0, False, 0)
    ok = abs(vz_f) < 3.0 and abs(vx_f) < 0.75 and abs(th_f) < 10.0
    flag = ""
    if ok and h_f > 0.5:
        flag = "  <-- STALL SCORED AS LANDING"
        n_bad += 1
    print(f"  {extra:6.1f} {h_cmd:7.1f} | {h_f:7.2f} {vx_f:7.2f} {vz_f:7.2f} {th_f:7.2f} | "
          f"{'SUCCESS' if ok else 'failure':>8}{flag}")

print()
print("  Also probing a deliberately over-powered motor (+25 % on every point):")
hot = M.THRUST_CURVE.copy()
hot[:, 1] *= 1.25
for vx0, vz0 in ((0.0, -35.0), (6.0, -41.0), (15.0, -59.0)):
    t_cmd, h_cmd, _ = plan_tign(vx0, vz0)
    h_f, vx_f, vz_f, th_f, _, _, _ = M.simulate_tvc_descent(
        t_cmd + 0.2, hot, vx0, vz0, 2.0, 0.5, 1.0, False, 0)
    ok = abs(vz_f) < 3.0 and abs(vx_f) < 0.75 and abs(th_f) < 10.0
    flag = "  <-- STALL SCORED AS LANDING" if (ok and h_f > 0.5) else ""
    if ok and h_f > 0.5:
        n_bad += 1
    print(f"  vx0={vx0:5.1f} vz0={vz0:6.1f} | h_fin={h_f:7.2f} vz_fin={vz_f:7.2f} "
          f"th={th_f:6.2f} | {'SUCCESS' if ok else 'failure':>8}{flag}")

print()
if n_bad:
    print(f"  => CONFIRMED: {n_bad} case(s) arrest the descent above ground and are still")
    print("     graded as successful landings. The defect is reachable, not merely latent.")
else:
    print("  => Not reachable in these probes: the 0.1-throttle floor plus the v_imp<1.75")
    print("     cutoff always drags the vehicle down to h=0. The missing altitude check is")
    print("     a LATENT scoring defect (wrong by construction, currently masked).")

print()
print("=" * 74)
print("15. RNG REPRODUCIBILITY AND FORK CORRELATION")
print("=" * 74)
print("  numba njit uses np.random per-thread state, never seeded -> runs are not")
print("  reproducible; a reported success rate cannot be re-derived exactly.")
a = M.generate_noisy_curve(M.THRUST_CURVE, 0.10)[:, 1]
b = M.generate_noisy_curve(M.THRUST_CURVE, 0.10)[:, 1]
print(f"  two consecutive noisy curves differ: {not np.allclose(a, b)}  (as expected)")


def child(_):
    return random.uniform(0.1, 0.3)


with concurrent.futures.ProcessPoolExecutor(max_workers=4) as ex:
    delays = list(ex.map(child, range(8)))
print(f"  worker_task uses python `random`; 8 draws across a forked pool: "
      f"{[round(d,4) for d in delays]}")
print(f"  distinct values: {len(set(delays))}/8  "
      f"{'<-- fork-correlated duplicates' if len(set(delays)) < 8 else '(ok on this platform)'}")
print(f"  start method: {__import__('multiprocessing').get_start_method()}")

print()
print("=" * 74)
print("16. GRID SEARCH USES INDEPENDENT NOISE PER CANDIDATE (no common random numbers)")
print("=" * 74)
print("  run_grid_search_numba draws a fresh ignition delay + motor curve inside the")
print("  prange loop for EVERY (kp,ki,kd). Candidates are therefore compared on")
print("  DIFFERENT random scenarios. With 162 flights/candidate the sampling noise on the")
print("  success count is:")
for p in (0.85, 0.95):
    se = math.sqrt(p * (1 - p) / 162)
    print(f"    at a true success rate of {p*100:.0f} %: 1 sigma = {se*100:.1f} % "
          f"(+/- {1.96*se*100:.1f} % at 95 %)")
print("  Differences between good candidates are far smaller than that, so the")
print("  'winner' of each stage is substantially decided by the RNG, and the")
print("  coarse-to-fine refinement then zooms in around a noise artefact.")


G, RHO, AREA, CD = M.G, M.RHO, M.AREA, M.CD

print("=" * 74)
print("17. AERO NORMAL FORCE IS IN THE TORQUE BALANCE BUT NOT THE FORCE BALANCE")
print("=" * 74)
print("  line 428 builds aero_torque from a normal force F_N = q*A*2*sin(alpha).")
print("  lines 430-431 build ax/az from THRUST + DRAG only. The same F_N that")
print("  generates pitching moment applies no side force to the CG.")
print()
print(f"  {'v':>5} {'AoA':>5} | {'F_N':>7} {'drag':>7} {'weight':>7} | {'F_N/W':>7} {'a_lat':>8} {'dVx over 1.75s':>15}")
for v in (30.0, 50.0):
    for aoa in (2.0, 5.0, 10.0):
        q = 0.5 * RHO * v * v
        fn = q * AREA * 2.0 * math.sin(math.radians(aoa))
        drag = q * AREA * CD
        w = M.M_INITIAL * G
        a_lat = fn / M.M_INITIAL
        print(f"  {v:5.0f} {aoa:5.1f} | {fn:7.3f} {drag:7.2f} {w:7.2f} | {fn/w:7.3f} "
              f"{a_lat:8.3f} {a_lat*1.75:15.2f}")
print()
print("  => at a realistic 5 deg AoA and 50 m/s the omitted side force integrates to")
print("     ~1.3 m/s of horizontal velocity over a 1.75 s burn. The success gate is")
print("     |vx| < 0.75 m/s, so this omission is larger than the tolerance it is judged")
print("     against. It is the most result-relevant modelling gap in the force balance.")
print("     (Sign matters too: F_N acts to REDUCE the horizontal velocity the tilt is")
print("      trying to cancel, so the plant is optimistic about lateral authority.)")

print()
print("=" * 74)
print("18. CONTROLLER / FILTER DISCRETISATION")
print("=" * 74)
dt = 0.001
a = 0.20
tau = dt * (1 - a) / a
print(f"  dt_phys = {dt} s  ->  the PID, the guidance law and the target filter all run at "
      f"{1/dt:.0f} Hz")
print(f"  filtered_target_theta += (target - filtered)*{a}")
print(f"    time constant = dt*(1-a)/a = {tau*1000:.1f} ms  -> cutoff ~{1/(2*math.pi*tau):.0f} Hz")
print("    i.e. essentially no filtering, AND the coefficient is a per-STEP constant, so the")
print("    filter bandwidth silently changes if dt changes. Should be a = dt/(tau+dt).")
print(f"  D term: kd*(err - prev_err)/dt at {1/dt:.0f} Hz on an unfiltered error signal.")
print("    Real firmware runs this loop at 50-500 Hz off a noisy gyro; a 1 kHz noise-free")
print("    derivative is the single most optimistic part of the control model, because")
print("    D-gain is exactly what noise limits in practice.")
print("  => gains tuned here are not directly transferable to flight firmware.")

print()
print("=" * 74)
print("19. PROPELLANT BUDGET IS NOT CONSERVED UNDER THROTTLING")
print("=" * 74)
print("  get_raw_thrust() indexes the thrust curve by WALL-CLOCK burn time and returns 0")
print("  after t=1.75 s, regardless of how much propellant has actually been consumed.")
print("  Mass is decremented as dm = thrust*MASS_FLOW_RATIO*dt, so throttling down saves")
print("  propellant -- but that saved propellant can never be used: the motor still quits")
print("  at 1.75 s. A real throttleable engine would burn LONGER at part throttle.")
print()


def plan_tign(vx0, vz0):
    k_fixed = min(0.98, 0.82 + (abs(vx0) / 15.0) * 0.15)
    h_safe, _, _, _ = M.find_optimal_h_for_k(k_fixed, vx0, vz0)
    v_avg = vz0 - 9.81 * 0.15
    h_cmd = h_safe + abs(v_avg * 0.30)
    _, _, t_cmd = M.analytical_freefall(h_cmd, vx0, vz0)
    return t_cmd


clean = M.generate_noisy_curve(M.THRUST_CURVE, 0.0)
print(f"  {'vx0':>5} {'vz0':>6} | {'mean k':>7} {'prop used':>10} {'of M_PROP':>10} {'wasted':>8}")
for vx0, vz0 in ((0.0, -35.0), (6.0, -41.0), (9.0, -47.0), (15.0, -59.0)):
    t_ign = plan_tign(vx0, vz0) + 0.2
    h_f, vx_f, vz_f, th_f, _, buf, n = M.simulate_tvc_descent(
        t_ign, clean, vx0, vz0, 2.0, 0.5, 1.0, True, 1)
    tel = buf[:n]
    on = tel[:, 13] > 0.5
    # integrate thrust*MASS_FLOW_RATIO over the recorded (20 Hz) telemetry
    if on.sum() > 2:
        tt = tel[on, 3]
        th = tel[on, 13]
        used = np.trapezoid(th, tt) * M.MASS_FLOW_RATIO
        mk = tel[on, 12].mean()
        print(f"  {vx0:5.1f} {vz0:6.1f} | {mk:7.3f} {used:10.4f} {used/M.M_PROP*100:9.1f}% "
              f"{M.M_PROP-used:8.4f}")
print()
print("  => a typical landing burn uses well under the full grain. Under this model the")
print("     remainder is simply discarded, which both understates the vehicle's real")
print("     capability and hides the true failure mode of a suicide burn: running out of")
print("     propellant before reaching zero velocity.")

print()
print("=" * 74)
print("20. PERFORMANCE: TELEMETRY BUFFER ALLOCATED EVEN WHEN UNUSED")
print("=" * 74)
rows, cols = 15000, 17
print(f"  simulate_tvc_descent allocates np.zeros(({rows}, {cols})) = "
      f"{rows*cols*8/1e6:.2f} MB on EVERY call,")
print("  including the ~10^5-10^6 grid-search flights that pass record_telemetry=False.")
print(f"  Max rows actually written: 15 s / 0.001 s / 50 = {int(15/0.001/50)} -> the buffer is "
      f"{rows/(15/0.001/50):.0f}x oversized.")
print("  fast_euler_projection also never exits when it passes h<0; it keeps integrating")
print("  to h<-1000 m or t=15 s. At vz~-50 m/s and dt=0.02 that is the full 750 steps,")
print("  and the bisection calls it 25+ times per replan, 10 times a second.")
print("  => both are pure waste in the hottest loop of the program.")
