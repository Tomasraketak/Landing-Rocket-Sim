# Measured results

3240 scenarios per configuration (6 × 9 initial states × 60 runs), **common random
numbers** — every configuration flies the identical scenario list, so differences are real
rather than sampling noise. Reproduce with `python3 lander_v2.py --runs 60`.

Gates: `|vz| < 3 m/s`, `|vx| < 0.75 m/s`, `|θ| < 10°` (the original three) **plus**
`|ω| < 60 °/s` and `h < 0.25 m` — the two the original omitted (it never checked that the
vehicle actually reached the ground, nor that it was not tumbling). "penalty" is a smooth
quadratic cost that keeps discriminating after the pass rate saturates at 100%.

---

## Profile 0 — your specification

Random ignition delay U(0.1, 0.3) s plus slight thrust variation. Nothing else.

| configuration | strict % | penalty | p95 \|vz\| | p95 \|vx\| | p95 \|θ\| | dry % |
|---|---|---|---|---|---|---|
| baseline — your control law on corrected physics | 91.79 | 0.564 | 1.52 | 0.868 | 6.33° | 0.2 |
| baseline + **D from the gyro** (3-line change) | 99.23 | 0.397 | 1.51 | 0.663 | 2.38° | — |
| + thrust normalisation alone | 79.88 | 1.348 | 1.51 | 1.964 | 6.13° | 0.9 |
| + **cascaded attitude/rate loop** | **100.00** | 0.239 | 1.46 | 0.119 | 0.39° | 0.0 |
| + corrected ignition pad, Illinois solve | **100.00** | 0.237 | 1.46 | 0.100 | 0.30° | 0.0 |

## Profile 1 — full dispersions

Adds 3 m/s steady wind with 1.2 m/s gusts (τ = 0.6 s), 1.5% dry-mass and 8% Cd spread,
0.30° nozzle/CG misalignment, and your fused-sensor error budget (bounded attitude error
0.5° 1σ, gyro 0.10 °/s bias + 0.20 °/s noise, altimeter 0.20 m bias + 0.10 m noise,
velocity 0.10 m/s, accelerometer 0.10 m/s²).

| configuration | strict % | penalty | p95 \|vz\| | p95 \|vx\| | p95 \|θ\| | dry % |
|---|---|---|---|---|---|---|
| baseline | 14.48 | 30.32 | 3.19 | 6.034 | 79.27° | 3.1 |
| baseline + **D from the gyro** | 76.20 | 1.226 | 1.58 | 1.326 | 6.02° | — |
| + thrust normalisation alone | 14.20 | 32.00 | 3.16 | 5.969 | 85.03° | 0.3 |
| + **cascaded attitude/rate loop** | 91.85 | 0.565 | 1.56 | 0.918 | 3.16° | 6.3 |
| + corrected ignition pad, Illinois solve | **92.28** | 0.547 | 1.56 | 0.907 | 2.61° | 6.5 |

---

## What the two tables say together

**The baseline's derivative term is the dominant weakness, and it is nearly free to fix.**
Under profile 0 the baseline looks healthy at 91.8%. Under realistic sensor noise it
collapses to **14.5%** with a 95th-percentile attitude error of **79°** — the vehicle is
tumbling. The cause is `d_term = kd * (theta_err - prev_err) / dt`: differentiating a noisy
attitude estimate at 200 Hz. With 0.1° of attitude noise and dt = 5 ms that is ~0.35 rad/s of
pure noise into the D path, which after the ×10 servo scaling saturates the actuator.

Taking the derivative from the **gyro** instead — the rate you already measure — recovers
**14.5% → 76.2%** while keeping the rest of the loop untouched. This is the single
highest-value change in the whole study and it is three lines.

**The cascade is the next step and it is worth taking.** On top of gyro-derived D, the full
cascade adds **76.2% → 91.9%** and halves p95 |θ| again (6.02° → 3.16°). It also makes the
gains physically meaningful: bandwidth ω_n = 9.0 rad/s and damping ζ = 1.0, retuned under
common random numbers, with **k_i = 0** — no integral trim is needed once dynamic inversion
removes the thrust-dependent gain.

**Thrust normalisation is not a standalone improvement.** Alone it *hurts* (91.8% → 79.9%),
because rescaling the command invalidates PID gains tuned for the un-normalised loop. It is
an enabler for the cascade, not a drop-in.

**The planner change is about compute, not accuracy.** It contributes +0.4 points, but cuts
the replan from 28 trajectory projections to 7.2 — which is what makes the guidance fit
comfortably on the RP2350 (19% CPU duty → 0.8%). See `docs/EMBEDDED.md`.

**The flight-realistic number.** Removing every cheat the original relied on — no knowledge
of the realised motor curve, thrust inferred from the IMU, guidance on the noisy nav solution
— the final configuration still achieves **99.91%** under profile 0 and **71.85%** under
profile 1.

---

## Ideas measured and rejected

Profile 0 / profile 1 strict %, at the top ladder stage (100.00 / 92.28 is the reference):

| idea | prof 0 | prof 1 | why it failed |
|---|---|---|---|
| Command rate + acceleration feedforward | 70.74 | 63.55 | Requires differentiating the commanded attitude twice at 200 Hz; the command is rebuilt by the planner at 10 Hz so it contains steps, and a second difference of a stepped signal is noise. Low-passing at τ = 80 ms and clamping was not enough. |
| Constant-velocity terminal descent | 75.96 | 68.12 | p95 \|vz\| blew out to 15.3 m/s and a quarter of tanks ran dry. Engaging on altitude alone took over at −15 m/s commanding 35 m/s² when stopping needed 72; and the `G + vz²/(2h)` floor pinned throttle at max as h→0. Even fixed, it lost to letting the plan land the vehicle. |
| 0.35 m plan altitude margin | 97.59 | 85.19 | Solving the plan to stop 0.35 m *above* the pad makes the planner **hover** there. 100% of flights ran dry. Robustness belongs in the ignition altitude, not the terminal target. |
| Integral-of-vx wind trim | 33.83 | 34.48 | Correct reasoning (the ZEV term vanishes as vx→0 so it cannot hold a standing tilt against wind) but the integral adds lag and parks \|vx\| on an offset. Lost in **both** profiles. |
| ZEM/ZEV position control | 87.78 | 67.72 | Buys landing-point accuracy at the cost of vertical margin, and the success criteria never score landing position. Enable only with a landing-accuracy requirement. `OPT_POSCTL`. |

## Sensitivity

Feeding the controller an aero feedforward arm wrong by 1.71× (the original's plant/feedforward
discrepancy) changes strict success by **0.00 points** in profile 0 and **+0.37** in profile 1
— i.e. nothing. Once the rate loop is in place it rejects the residual torque anyway.
Feedforward gain accuracy matters most when the feedback is weak.

## Figures

- `ab_heatmap_profile0.png`, `ab_heatmap_profile1.png` — success rate per initial condition,
  baseline vs final, plus the difference.
- `ab_trajectory.png` — altitude, velocity, attitude and servo traces, baseline vs final.
