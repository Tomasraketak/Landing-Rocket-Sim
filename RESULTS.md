# Measured results

2880 scenarios per configuration (6 × 8 entry states × 60 runs), **common random numbers** —
every configuration flies the identical scenario list, so differences are real rather than
sampling noise. Reproduce with `python3 lander_v2.py --runs 60` and
`python3 tools/make_figures.py`.

Motor: **solid** grain with a thrust-diverting clamp. Clamping wastes impulse and cannot
extend the ~1.7 s burn.

Gates: `|vz| < 3 m/s`, `|vx| < 0.75 m/s`, `|θ| < 10°`, `|ω| < 60 °/s`, and `h < 0.25 m`
(the vehicle must actually be on the ground, and not tumbling). "penalty" is a smooth
quadratic cost that keeps discriminating after the pass rate saturates.

Dispersion profiles:

- **Profile 0, design** — random ignition delay U(0.1, 0.3) s plus grain variation
  (1 % impulse, 2 % burn rate). Nothing else.
- **Profile 1, full** — adds 3 m/s steady wind with 1.2 m/s gusts (τ = 0.6 s), 1.5 % dry-mass
  and 8 % Cd spread, 0.30° nozzle/CG misalignment, and the flight sensor budget: bounded
  fused-attitude error 0.5° 1σ, gyro 0.10 °/s bias + 0.20 °/s noise, altimeter 0.20 m bias +
  0.10 m noise, velocity 0.10 m/s, accelerometer 0.10 m/s².

---

## Control configurations

Entry envelope: **|Vz| = 20 – 55 m/s at 85 m**, |Vx| = 0 – 15 m/s.

| configuration | strict % | penalty | p95 \|vz\| | p95 \|vx\| | p95 \|θ\| |
|---|---|---|---|---|---|
| **Profile 0 — design** | | | | | |
| single-loop PID, D from d(err)/dt | 70.03 | 1.775 | 3.03 | 1.246 | 16.82° |
| single-loop PID, D from the gyro | 90.35 | 0.995 | 2.85 | 0.699 | 9.29° |
| cascade + dynamic inversion | 94.72 | 0.601 | 2.86 | 0.290 | 4.27° |
| cascade + planner + altitude ignition | **95.03** | 0.568 | 2.95 | 0.220 | 3.94° |
| **Profile 1 — full** | | | | | |
| single-loop PID, D from d(err)/dt | 6.91 | 20.517 | 4.72 | 5.294 | 59.38° |
| single-loop PID, D from the gyro | 72.60 | 2.055 | 3.90 | 1.668 | 12.77° |
| cascade + dynamic inversion | 87.22 | 1.233 | 3.93 | 0.929 | 7.19° |
| cascade + planner + altitude ignition | **87.78** | 1.006 | 3.34 | 0.911 | 6.90° |

**Read the ceiling correctly.** The residual failures live almost entirely at 50–55 m/s. From
20 to 45 m/s the shipped configuration scores 99.4–100 % under design dispersions and
87–94 % under full ones.

### What each change is worth

**D from the gyro — the single highest-value change, three lines.** `(theta_err - prev_err)/dt`
differentiates a noisy attitude estimate; 0.1° of noise at 200 Hz injects ~0.35 rad/s into D,
which after the ×10 servo scaling saturates the actuator. Under the full sensor budget the
loop collapses to **6.9 %** with p95 |θ| = 59.4° — tumbling. Using the measured gyro rate
recovers **6.9 % → 72.6 %**.

**Cascade + dynamic inversion.** Adds **72.6 % → 87.2 %** and halves attitude error again
(12.77° → 7.19°). Also makes the gains physically meaningful — bandwidth and damping ratio —
because inverting the actuator removes the 230× thrust-dependent gain sweep.

**Thrust normalisation is not a standalone change.** Applied to a single-loop PID whose
constants were tuned for the un-normalised loop it *hurts*, because rescaling the command
invalidates those constants. It is an enabler for the cascade, not a drop-in.

**Planner and altitude ignition are a compute win at performance parity.** The Illinois
warm-start solve cuts 28 trajectory projections per replan to 7.2 (19 % → 0.8 % RP2350 duty),
and altitude-triggered ignition recovers what the corrected ignition pad costs. Measured on
its own, altitude triggering is worth **+3.0 points**, concentrated at the high end of the
envelope where altitude margin is thinnest.

---

## Where the envelope runs out

Shipped configuration (cascade + planner + altitude ignition), by entry speed at 85 m:

| entry \|Vz\| | design % | full % | p95 \|vz\| full | clamp waste | burnout | h_ign |
|---|---|---|---|---|---|---|
| 20 m/s | 99.4 | 86.7 | 2.32 | 41.2 m/s | 36 % | 22.1 m |
| 25 m/s | 100.0 | 92.2 | 2.21 | 38.9 | 36 % | 23.7 m |
| 30 m/s | 100.0 | 91.4 | 2.38 | 36.9 | 46 % | 25.9 m |
| 35 m/s | 99.7 | 93.9 | 2.39 | 34.8 | 63 % | 28.6 m |
| 40 m/s | 100.0 | 93.6 | 2.40 | 31.6 | 67 % | 31.4 m |
| 45 m/s | 99.7 | 91.4 | 2.60 | 28.6 | 75 % | 34.9 m |
| 50 m/s | 88.9 | 83.6 | 5.65 | 26.0 | 88 % | 38.7 m |
| 55 m/s | 72.5 | 69.4 | 9.27 | 22.5 | 91 % | 42.3 m |

Entry *horizontal* speed barely matters across the whole 0–15 m/s range.

**Only the top of the range fails.** From 20 to 45 m/s the shipped configuration scores
99.4–100 % under design dispersions. At 50 and 55 m/s clamp waste has fallen to ~22 m/s,
burnout-before-touchdown has risen to 91 %, and the grain runs out before the velocity does.

**The low end is cheap, not marginal.** At 20 m/s the vehicle discards 41 m/s of impulse it
never needs, and still lands 99.4 % of the time. An *intermediate* configuration — cascade
without the corrected ignition pad — did struggle there (91 % design, 80 % full, p95 |vz|
7.4 m/s), because its ignition altitude prediction degrades over the long slow freefall from
85 m. The corrected pad plus altitude-triggered ignition removes that entirely. A
minimum-ignition-altitude floor was also tested and **rejected**: 22 m changes nothing, 26 m
is worth +0.34 points (within noise), and 30 m costs 1.7 points by forcing early burnout.

**Recommendation: keep entry below ~45 m/s at 85 m.** Above that it is a vehicle-sizing
problem, not a guidance one.

## ΔV budget

The vertical channel closes exactly:

```
dVz_achieved = dv_raw − dv_clamp − dv_tilt + dv_aero − dv_gravity
```

Verified to **0.005 %** (mean |error| 0.0025 m/s over 1080 flights). Mean budget, profile 1:

| term | ΔV (m/s) |
|---|---|
| grain delivers, along body axis | **+94.1** |
| clamp waste, diverted sideways | **−32.6** |
| gravity during the burn | −16.8 |
| falling after burnout | −0.7 |
| tilt / steering | **−0.6** |
| aero credit | +1.8 |
| = speed actually killed | **45.2** |

By entry speed, clamp waste falls (41.2 → 22.5 m/s from |Vz| 20 → 55) while burnout-before-
touchdown rises from 36 % to 91 %.

**Steering is the smallest term in the budget.** Perfect steering would recover 0.5 m/s
against a several-m/s shortfall at the top of the envelope, so the limit cannot be a
gain-tuning problem. Clamp waste is also not a free variable: the grain always burns fully, so waste is
whatever remains after arresting the descent. The only lever is the ignition altitude, which
is bounded below by the need to survive a weak motor and the igniter delay.

## Gain pre-calibration

`tools/precalibrate.py`, coarse-to-fine over bandwidth, damping, integral trim and a
bandwidth *schedule* on entry speed, all under common random numbers against profile 1:

| metric | uncalibrated | calibrated | change |
|---|---|---|---|
| strict success (%) | 78.47 | 79.17 | +0.69 |
| mean penalty | 1.7514 | 1.7158 | −0.036 |
| p95 \|θ\| (deg) | 7.27 | 8.55 | +1.28 |
| p95 \|vx\| (m/s) | 0.931 | 0.888 | −0.043 |
| tilt ΔV loss (m/s) | 0.536 | 0.532 | −0.004 |

Calibrated result: **ω_n = 9.5 rad/s, ζ = 0.9, k_i = 0, schedule slope = 0.000**.

Three findings, all negative and all useful:

- The **schedule slope fits to zero.** Scheduling bandwidth on entry speed buys nothing,
  because dynamic inversion has already removed the gain variation a schedule would
  compensate for.
- **+0.69 points is within 1σ** on 864 scenarios, and it trades p95 |θ| for p95 |vx| under the
  penalty weighting. The shipped default stays ω_n = 9.0, ζ = 1.0, k_i = 0.
- **k_i = 0 is genuine.** With dynamic inversion the rate loop holds attitude against the
  0.30° nozzle misalignment with no integral trim at all.

So the gains were already near-optimal, and calibration's value is confirming that rather
than improving on it. It does not touch the impulse limit.

---

## Ideas measured and rejected

Profile 0 / profile 1 strict %.

| idea | prof 0 | prof 1 | why it failed |
|---|---|---|---|
| Command rate + acceleration feedforward | 61.20 | 56.85 | Requires differentiating the commanded attitude twice at 200 Hz. The command is rebuilt by the planner at 10 Hz so it contains steps, and a second difference of a stepped signal is noise. Low-passing at τ = 80 ms and clamping was not enough. |
| Constant-velocity terminal descent | 80.40 | 74.63 | p95 \|vz\| blew out to 15.3 m/s and a quarter of grains ran out early. Engaging on altitude alone took over at −15 m/s commanding 35 m/s² when stopping needed 72; and a `g + vz²/(2h)` floor pinned the clamp wide open as h→0. Even after gating on speed and removing the floor it lost to simply letting the plan land the vehicle. |
| 0.35 m plan altitude margin | 80.83 | 75.74 | Solving the plan to stop 0.35 m *above* the pad makes the planner **hover** there — 100 % of flights burned out hovering. Robustness belongs in the ignition altitude, not the terminal target. |
| Integral-of-vx wind trim | 40.37 | 39.41 | Sound reasoning (the ZEV term vanishes as vx→0, so it cannot hold a standing tilt against wind) but the integral adds lag and parks \|vx\| on an offset. Lost in **both** profiles. |
| ZEM/ZEV position control | 62.22 | 45.83 | Buys landing-point accuracy at the cost of vertical margin, and the gates never score landing position. Enable only with a landing-accuracy requirement (`OPT_POSCTL`). |
| Bandwidth schedule on entry speed | — | — | Slope fits to 0.000; dynamic inversion already removed what it would compensate. |

## Sensitivity

Feeding the controller an aero feedforward moment arm wrong by 1.71× changes strict success by
**−0.06 points** (profile 0) and **+0.06** (profile 1) — i.e. nothing. Once the rate loop is in
place it rejects the residual torque regardless. Feedforward gain accuracy matters most when
the feedback is weak.

## Flight-realistic numbers

Removing both simulation advantages — no knowledge of the realised grain, thrust inferred from
the IMU, guidance on the noisy nav solution — the final configuration achieves **82.13 %**
(profile 0) and **55.37 %** (profile 1), both still capped by the same impulse limit.

## Figures

All in `figures/`, regenerated by `python3 tools/make_figures.py`:

| figure | what it shows |
|---|---|
| `fig1_success_envelope.png` | success across the entry grid, both profiles |
| `fig2_controller_comparison.png` | strict %, p95 \|θ\|, p95 \|vx\| per configuration |
| `fig3_touchdown_dispersion.png` | touchdown velocities against the gate box |
| `fig4_single_flight.png` | one flight: altitude, speed, attitude, servo, thrust |
| `fig5_impulse_limit.png` | success and p95 \|vz\| vs entry speed |
| `fig6_monte_carlo_bundle.png` | 200 flights overlaid, coloured by outcome |
| `fig7_deltav_budget.png` | ΔV waterfall and loss breakdown vs entry speed |
