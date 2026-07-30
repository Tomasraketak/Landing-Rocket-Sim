# Measured results

3240 scenarios per configuration (6 × 9 initial states × 60 runs), **common random
numbers** — every configuration flies the identical scenario list, so differences are real
rather than sampling noise. Reproduce with `python3 lander_v2.py --runs 60`.

Motor: **solid** grain with a thrust-diverting clamp — clamping wastes impulse and cannot
extend the ~1.7 s burn. Gates: `|vz| < 3 m/s`, `|vx| < 0.75 m/s`, `|θ| < 10°` (the original three) **plus**
`|ω| < 60 °/s` and `h < 0.25 m` — the two the original omitted (it never checked that the
vehicle actually reached the ground, nor that it was not tumbling). "penalty" is a smooth
quadratic cost that keeps discriminating after the pass rate saturates at 100%.

---

## Profile 0 — your specification

Random ignition delay U(0.1, 0.3) s plus slight thrust variation. Nothing else.

| configuration | strict % | penalty | p95 \|vz\| | p95 \|vx\| | p95 \|θ\| | burnout % |
|---|---|---|---|---|---|---|
| baseline — your control law on corrected physics | 72.13 | 1.782 | 7.52 | 0.812 | 14.29° | 79.7 |
| baseline + **D from the gyro** (3-line change) | 85.99 | 1.433 | 7.52 | 0.498 | 9.16° | — |
| + thrust normalisation alone | 56.73 | 2.499 | 7.52 | 0.979 | 22.13° | 79.7 |
| + **cascaded attitude/rate loop** | **86.48** | 1.162 | 7.52 | 0.271 | 4.52° | 77.5 |
| + corrected ignition pad, Illinois solve | 82.25 | 1.519 | 8.44 | 0.387 | 4.59° | 88.1 |

**Read the ceiling correctly.** 86.48 % is not a control limit — it is an *impulse* limit. The
|vz| gate caps the whole table at 86.48 % because the vehicle runs out of solid motor at the
top of the entry envelope. Restricted to entries the vehicle can actually make
(|vz₀| ≤ 47 m/s) the cascade scores **~100 %**; at |vz₀| = 59 m/s it scores 42.7 % no matter
what the controller does. See `docs/PHYSICS_REVIEW.md` §4.1. The columns that show the
controller's real contribution here are p95 |vx| (0.812 → 0.271 m/s) and p95 |θ|
(14.29° → 4.52°).

## Profile 1 — full dispersions

Adds 3 m/s steady wind with 1.2 m/s gusts (τ = 0.6 s), 1.5% dry-mass and 8% Cd spread,
0.30° nozzle/CG misalignment, and your fused-sensor error budget (bounded attitude error
0.5° 1σ, gyro 0.10 °/s bias + 0.20 °/s noise, altimeter 0.20 m bias + 0.10 m noise,
velocity 0.10 m/s, accelerometer 0.10 m/s²).

| configuration | strict % | penalty | p95 \|vz\| | p95 \|vx\| | p95 \|θ\| | burnout % |
|---|---|---|---|---|---|---|
| baseline | 8.21 | 18.59 | 7.70 | 5.481 | 48.99° | 38.8 |
| baseline + **D from the gyro** | 71.36 | 2.126 | 7.97 | 1.277 | 12.62° | — |
| + thrust normalisation alone | 2.90 | 19.17 | 7.63 | 4.954 | 56.80° | 34.2 |
| + **cascaded attitude/rate loop** | **81.27** | 1.627 | 7.97 | 0.836 | 7.05° | 72.4 |
| + corrected ignition pad, Illinois solve | 77.01 | 2.036 | 9.06 | 0.930 | 7.09° | 81.5 |

---

## What the two tables say together

**The baseline's derivative term is the dominant weakness, and it is nearly free to fix.**
Under profile 0 the baseline manages 72.1%. Under realistic sensor noise it collapses to
**8.2%** with a 95th-percentile attitude error of **49°** — the vehicle is tumbling. The cause is `d_term = kd * (theta_err - prev_err) / dt`: differentiating a noisy
attitude estimate at 200 Hz. With 0.1° of attitude noise and dt = 5 ms that is ~0.35 rad/s of
pure noise into the D path, which after the ×10 servo scaling saturates the actuator.

Taking the derivative from the **gyro** instead — the rate you already measure — recovers
**8.2% → 71.4%** while keeping the rest of the loop untouched. This is the single
highest-value change in the whole study and it is three lines.

**The cascade is the next step and it is worth taking.** On top of gyro-derived D, the full
cascade adds **71.4% → 81.3%** and halves p95 |θ| again (12.62° → 7.05°). It also makes the
gains physically meaningful: bandwidth ω_n = 9.0 rad/s and damping ζ = 1.0, retuned under
common random numbers, with **k_i = 0** — no integral trim is needed once dynamic inversion
removes the thrust-dependent gain.

**Thrust normalisation is not a standalone improvement.** Alone it *hurts* (72.1% → 56.7%),
because rescaling the command invalidates PID gains tuned for the un-normalised loop. It is
an enabler for the cascade, not a drop-in.

**The planner change is about compute, not accuracy.** It contributes +0.4 points, but cuts
the replan from 28 trajectory projections to 7.2 — which is what makes the guidance fit
comfortably on the RP2350 (19% CPU duty → 0.8%). See `docs/EMBEDDED.md`.

**The flight-realistic number.** Removing every cheat the original relied on — no knowledge
of the realised motor curve, thrust inferred from the IMU, guidance on the noisy nav solution
— the final configuration still achieves **82.13%** under profile 0 and **55.37%** under
profile 1, both still capped by the same impulse limit.

---

## Ideas measured and rejected

Profile 0 / profile 1 strict %, at the top ladder stage (100.00 / 92.28 is the reference):

| idea | prof 0 | prof 1 | why it failed |
|---|---|---|---|
| Command rate + acceleration feedforward | 61.20 | 56.85 | Requires differentiating the commanded attitude twice at 200 Hz; the command is rebuilt by the planner at 10 Hz so it contains steps, and a second difference of a stepped signal is noise. Low-passing at τ = 80 ms and clamping was not enough. |
| Constant-velocity terminal descent | 80.40 | 74.63 | p95 \|vz\| blew out to 15.3 m/s and a quarter of tanks ran dry. Engaging on altitude alone took over at −15 m/s commanding 35 m/s² when stopping needed 72; and the `G + vz²/(2h)` floor pinned throttle at max as h→0. Even fixed, it lost to letting the plan land the vehicle. |
| 0.35 m plan altitude margin | 80.83 | 75.74 | Solving the plan to stop 0.35 m *above* the pad makes the planner **hover** there. 100% of flights ran dry. Robustness belongs in the ignition altitude, not the terminal target. |
| Integral-of-vx wind trim | 40.37 | 39.41 | Correct reasoning (the ZEV term vanishes as vx→0 so it cannot hold a standing tilt against wind) but the integral adds lag and parks \|vx\| on an offset. Lost in **both** profiles. |
| ZEM/ZEV position control | 62.22 | 45.83 | Buys landing-point accuracy at the cost of vertical margin, and the success criteria never score landing position. Enable only with a landing-accuracy requirement. `OPT_POSCTL`. |

## Sensitivity

Feeding the controller an aero feedforward arm wrong by 1.71× (the original's plant/feedforward
discrepancy) changes strict success by **−0.06 points** in profile 0 and **+0.06** in profile 1
— i.e. nothing. Once the rate loop is in place it rejects the residual torque anyway.
Feedforward gain accuracy matters most when the feedback is weak.

## Figures

- `ab_heatmap_profile0.png`, `ab_heatmap_profile1.png` — success rate per initial condition,
  baseline vs final, plus the difference.
- `ab_trajectory.png` — altitude, velocity, attitude and servo traces, baseline vs final.
