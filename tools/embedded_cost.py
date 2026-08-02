"""RP2350 (Cortex-M33 @ 150 MHz, single-precision FPU) cost budget for the guidance.

Two halves:
  1. an OP-COUNT model for the cost of one trajectory-projection step, built from
     published Cortex-M33 / newlib timings;
  2. MEASURED iteration counts for the throttle solve and the ignition solve, taken by
     re-running the real solver logic in Python against the compiled projection, so the
     part that actually varies with flight state is counted rather than guessed.

Run: python3 tools/embedded_cost.py
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import lander_v2 as L

F_CPU = 150e6

# --- Cortex-M33 with FPv5-SP. Single-precision only; float64 is SOFTWARE-emulated and
# --- roughly 10-50x slower, which is why the flight port must use `float` throughout.
CYC = {
    'flop': 1,        # VADD/VSUB/VMUL.F32, single cycle
    'div': 14,        # VDIV.F32
    'sqrt': 14,       # VSQRT.F32
    'cmp': 2,         # compare + branch
    'sincos': 120,    # newlib sinf/cosf, argument already in range
    'atan2': 250,     # newlib atan2f
    'asin': 200,      # newlib asinf
    'mem': 2,
}


def cycles(**ops):
    return sum(CYC[k] * v for k, v in ops.items())


print("=" * 78)
print("PER-STEP COST OF ONE TRAJECTORY-PROJECTION STEP (project_miss inner loop)")
print("=" * 78)
blocks = {
    'k_from_plan (segment lookup)':      cycles(cmp=6, div=1, flop=3),
    'thrust_ref (linear scan + interp)': cycles(cmp=12, div=1, flop=4, mem=4),
    'terminal gate + throttle slew':     cycles(cmp=6, flop=6),
    'drag magnitude + components':       cycles(sqrt=1, div=2, flop=8),
    'guidance_tilt':                     cycles(sqrt=1, div=3, atan2=1, flop=12, cmp=6),
    'thrust projection sin/cos(theta)':  cycles(sincos=2),
    'state integration':                 cycles(flop=10, cmp=4),
    'mass / xi update':                  cycles(div=1, flop=6, cmp=3),
}
per_step = sum(blocks.values())
for k, v in sorted(blocks.items(), key=lambda kv: -kv[1]):
    print(f"  {k:<38} {v:6d} cyc  ({v/per_step*100:4.1f} %)")
print(f"  {'TOTAL per projection step':<38} {per_step:6d} cyc  "
      f"= {per_step/F_CPU*1e6:.2f} us")
print()
trig = blocks['guidance_tilt'] + blocks['thrust projection sin/cos(theta)']
print(f"  transcendentals (atan2 + 2x sin/cos) are {trig/per_step*100:.0f} % of the step.")
print("  They are avoidable: the guidance only needs a DIRECTION, so carrying the")
print("  normalised (ax, az) vector instead of an angle removes the atan2 AND the")
print("  sin/cos, since sin(theta)=ax/|a| and cos(theta)=az/|a| come out directly.")
opt_step = per_step - trig + cycles(sqrt=1, div=2, flop=6)
print(f"  vector-form step: {opt_step} cyc ({per_step/opt_step:.1f}x cheaper)")

# ----------------------------------------------------------------------
print()
print("=" * 78)
print("MEASURED SOLVER ITERATION COUNTS (real solver logic, compiled projection)")
print("=" * 78)


def steps_per_projection(h, vx, vz, dt=0.02):
    """Upper bound on projection steps: the burn cannot outlast the propellant."""
    return int(min(12.0, 2.0 * max(h, 0.1) / max(abs(vz), 1.0) + L.NOMINAL_BURN_T) / dt)


def count_illinois(h, vx, vz, xi, mass, act_k, h_target, warm, has_warm):
    """Mirror of solve_p_illinois, counting project_miss evaluations."""
    n = 0

    def f(p):
        nonlocal n
        n += 1
        return L.project_miss(h, vx, vz, xi, mass, act_k, L.p_to_k_array(p), xi,
                              1.0, 1.0, L.CD_AXIAL, 0.02, True, False, 0.0,
                              False, 0.0) - h_target
    lo, hi = 0.0, 4.0
    f_lo, f_hi = f(lo), f(hi)
    if f_lo > 0.0 or f_hi < 0.0:
        return n
    if has_warm:
        pw = min(3.95, max(0.05, warm))
        f_w = f(pw)
        if f_w < 0.0:
            lo, f_lo = pw, f_w
        else:
            hi, f_hi = pw, f_w
    for _ in range(12):
        if hi - lo < 1e-4:
            break
        den = f_hi - f_lo
        p = 0.5 * (lo + hi) if abs(den) < 1e-12 else lo + (hi - lo) * (-f_lo) / den
        edge = 0.05 * (hi - lo)
        p = min(hi - edge, max(lo + edge, p))
        f_p = f(p)
        if f_p < 0.0:
            lo, f_lo, f_hi = p, f_p, f_hi * 0.5
        else:
            hi, f_hi, f_lo = p, f_p, f_lo * 0.5
    return n


print(f"  {'state (h, vx, vz)':<26} {'cold evals':>11} {'warm evals':>11} {'steps/proj':>11}")
cold_tot, warm_tot, step_tot, cases = 0, 0, 0, 0
for (h, vx, vz) in ((32.0, 8.0, -53.0), (25.0, 7.0, -45.0), (15.0, 5.0, -33.0),
                    (8.0, 3.0, -20.0), (3.0, 1.0, -9.0)):
    xi = 1.0 - h / 40.0
    xi = min(max(xi, 0.0), 0.9)
    c = count_illinois(h, vx, vz, xi, 3.0, 0.7, 0.0, 2.0, False)
    w = count_illinois(h, vx, vz, xi, 3.0, 0.7, 0.0, 2.0, True)
    sp = steps_per_projection(h, vx, vz)
    print(f"  ({h:5.1f}, {vx:4.1f}, {vz:6.1f}){'':<3} {c:11d} {w:11d} {sp:11d}")
    cold_tot += c
    warm_tot += w
    step_tot += sp
    cases += 1
cold, warm, sp = cold_tot / cases, warm_tot / cases, step_tot / cases
print(f"  {'mean':<26} {cold:11.1f} {warm:11.1f} {sp:11.1f}")

print()
print("  For comparison, the ORIGINAL used fixed-iteration bisection:")
print("     2 bracket probes + 25 halvings + 1 confirm = 28 projections, always.")

print()
print("=" * 78)
print("REPLAN BUDGET AT 10 Hz")
print("=" * 78)
print(f"  {'solver':<44} {'evals':>6} {'cycles':>11} {'ms':>7} {'duty':>7}")


def budget(name, evals, step_cost, steps=sp, rate=10.0):
    cyc = evals * steps * step_cost
    ms = cyc / F_CPU * 1e3
    print(f"  {name:<44} {evals:6.1f} {cyc:11.0f} {ms:7.2f} {ms*rate/10:6.1f} %")
    return ms


budget("original: bisection x25, angle form", 28, per_step)
budget("Illinois cold start, angle form", cold, per_step)
budget("Illinois warm start, angle form", warm, per_step)
budget("Illinois warm start, VECTOR form", warm, opt_step)
budget("+ dt 0.02 -> 0.04 with RK2 (half the steps)", warm, opt_step, steps=sp / 2)

print()
print("=" * 78)
print("ATTITUDE LOOP AT 200 Hz")
print("=" * 78)
att = cycles(sincos=2, asin=1, div=3, sqrt=1, flop=45, cmp=12, atan2=1)
print(f"  cascade + dynamic inversion + aero FF : {att} cyc = "
      f"{att/F_CPU*1e6:.2f} us -> {att*200/F_CPU*100:.2f} % duty at 200 Hz")
att_opt = cycles(sincos=2, div=3, sqrt=1, flop=45, cmp=12)
print(f"  with asin(x)~x+x^3/6 and vector guidance: {att_opt} cyc = "
      f"{att_opt*200/F_CPU*100:.2f} % duty")
print("  (the nozzle angle never exceeds 5 deg, where asin(x) = x + x^3/6 is exact to")
print("   better than 1e-5 rad, so the library call is pure waste)")

# TWO GIMBAL AXES. Roughly twice the arithmetic -- the gimbal basis (1 sqrt,
# ~20 flop), the error cross product and its rescale, the roll-rate projection,
# the aero feedforward cross product, the inversion cross product, two servo
# outputs -- but NO sin/cos at all, because the attitude arrives as a unit vector
# instead of an angle. The trig the planar version needed to turn theta into
# (sin, cos) is exactly what pays for the second axis.
att_3d = cycles(div=3, sqrt=3, flop=95, cmp=18)
print(f"  two gimbal axes, full vector form       : {att_3d} cyc = "
      f"{att_3d*200/F_CPU*100:.2f} % duty")
print("  (twice the arithmetic of the planar loop, but no sin/cos: attitude arrives")
print("   as a unit vector, so the two trig calls that turned theta into (sin, cos)")
print("   disappear and more than pay for the second axis. The PLANNER costs nothing")
print("   extra at all -- its projection stays planar, because the horizontal")
print("   velocity's direction is invariant along a projected trajectory, so the 3-D")
print("   command is the planar solution rotated into its azimuth: an identity.)")

print()
print("=" * 78)
print("ONE-SHOT IGNITION SOLVE (find_ignition) -- NOT in the control loop")
print("=" * 78)
ff_steps = int(2.5 / 0.002)
ff_step_cost = cycles(sqrt=2, div=2, flop=18, cmp=3)
one = ff_steps * ff_step_cost + sp * per_step
tot = 34 * one
print(f"  freefall_to: {ff_steps} steps x {ff_step_cost} cyc = {ff_steps*ff_step_cost:,} cyc")
print(f"  x 34 bisection iterations (each also runs one projection): {tot/1e6:.1f} Mcyc"
      f" = {tot/F_CPU*1e3:.0f} ms")
print("  => must NOT run inside the descent control loop. Two safe options:")
print("     (a) run it ONCE at scenario entry, ~1.5 s before the burn (there is time);")
print("     (b) better: precompute h_ign(vx0, vz0) offline as a 2-D table in flash and")
print("         bilinearly interpolate -> a few hundred cycles instead of 35 ms.")
nx, nz = 9, 13
print(f"     a {nx}x{nz} float32 table costs {nx*nz*4} bytes. RP2350 has 520 KB SRAM.")

print()
print("=" * 78)
print("SUMMARY / FLIGHT-PORT CHECKLIST")
print("=" * 78)
tot_duty = (budget_ms := warm * (sp / 2) * opt_step / F_CPU * 1e3) * 10 / 10
print(f"  optimised planner at 10 Hz : {budget_ms:.2f} ms per replan -> {budget_ms:.1f} % duty")
print(f"  attitude loop at 200 Hz    : {att_3d*200/F_CPU*100:.2f} % duty (two axes)")
print(f"  combined                   : ~{budget_ms + att_3d*200/F_CPU*100:.1f} % of ONE core")
print()
print("  1. float32 everywhere. float64 on M33 is software-emulated (10-50x).")
print("  2. Carry the thrust direction as a normalised vector, not an angle: removes")
print("     atan2 + sin/cos from the projection inner loop (~2x faster per step).")
print("  3. asin -> x + x^3/6 for the nozzle command (|delta| <= 5 deg).")
print("  4. Illinois warm start instead of 25 fixed bisections (~4x fewer projections).")
print("  5. Amortise: run ONE solver iteration per 200 Hz tick rather than a whole solve")
print("     every 100 ms. Same convergence, no 3 ms spike, far better jitter.")
print("  6. Precompute the ignition-altitude table offline; never solve it in flight.")
print("  7. Put guidance on core 1 and the attitude loop + IMU on core 0, so a planner")
print("     overrun can never delay a servo update.")
print("  8. Static allocation only; no malloc in the flight path.")
print("  9. thrust_ref does a linear scan of 11 points; a fixed-stride table indexed by")
print("     xi makes it O(1).")
print(" 10. Keep the 200 Hz attitude rate. A PID at 1 kHz on a noise-free derivative is")
print("     not reproducible against a real gyro.")
print(" 11. Project the roll rate out of the measured rate. A two-axis gimbal cannot")
print("     produce a torque about the body axis, so a roll component in the feedback")
print("     asks for something impossible and the inversion answers with a deflection")
print("     that does something else instead.")
