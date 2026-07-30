# Measured results

2160 scenarios per configuration (6 × 9 entry states × 40 runs), **common random numbers** —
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

| configuration | strict % | penalty | p95 \|vz\| | p95 \|vx\| | p95 \|θ\| |
|---|---|---|---|---|---|
| **Profile 0 — design** | | | | | |
| single-loop PID, D from d(err)/dt | 72.82 | 1.843 | 7.66 | 0.856 | 14.06° |
| single-loop PID, D from the gyro | 85.23 | 1.509 | 7.64 | 0.562 | 9.57° |
| cascade + dynamic inversion | **86.16** | 1.229 | 7.65 | 0.303 | 4.76° |
| cascade + planner + altitude ignition | 85.19 | 1.292 | 7.82 | 0.342 | 4.61° |
| **Profile 1 — full** | | | | | |
| single-loop PID, D from d(err)/dt | 7.96 | 17.552 | 7.92 | 5.348 | 44.80° |
| single-loop PID, D from the gyro | 72.64 | 2.170 | 8.30 | 1.184 | 13.25° |
| cascade + dynamic inversion | **81.02** | 1.695 | 8.32 | 0.859 | 7.24° |
| cascade + planner + altitude ignition | 80.60 | 1.783 | 8.46 | 0.883 | 7.50° |

**Read the ceiling correctly.** No row exceeds ~86 %, and the p95 |vz| column barely moves
between them, because the |vz| gate is capped by **motor impulse** rather than by control.
Restricted to entries the vehicle can physically make (|Vz₀| ≤ 47 m/s) every cascaded
configuration scores ~100 %. Judge the controller by p95 |vx| and p95 |θ|, which improve
roughly 3× and 3–6× respectively.

### What each change is worth

**D from the gyro — the single highest-value change, three lines.** `(theta_err - prev_err)/dt`
differentiates a noisy attitude estimate; 0.1° of noise at 200 Hz injects ~0.35 rad/s into D,
which after the ×10 servo scaling saturates the actuator. Under the full sensor budget the
loop collapses to **8.0 %** with p95 |θ| = 44.8° — tumbling. Using the measured gyro rate
recovers **8.0 % → 72.6 %**.

**Cascade + dynamic inversion.** Adds **72.6 % → 81.0 %** and halves attitude error again
(13.25° → 7.24°). Also makes the gains physically meaningful — bandwidth and damping ratio —
because inverting the actuator removes the 230× thrust-dependent gain sweep.

**Thrust normalisation is not a standalone change.** Applied to a single-loop PID whose
constants were tuned for the un-normalised loop it *hurts*, because rescaling the command
invalidates those constants. It is an enabler for the cascade, not a drop-in.

**Planner and altitude ignition are a compute win at performance parity.** The Illinois
warm-start solve cuts 28 trajectory projections per replan to 7.2 (19 % → 0.8 % RP2350 duty),
and altitude-triggered ignition recovers what the corrected ignition pad costs. Measured on
its own, altitude triggering is worth **+3.0 points**, concentrated where it matters:
85.3 % → 91.3 % at |Vz| = 50 m/s and 56.0 % → 65.3 % at 56 m/s.

---

## The envelope limit is propulsive

Profile 0, cascaded configuration:

| entry \|Vz\| | strict success | p95 \|vz\| | burnout before touchdown |
|---|---|---|---|
| 35 m/s | 100.0 % | 2.23 | 50 % |
| 41 m/s | 100.0 % | 1.96 | 59 % |
| 44 m/s | 100.0 % | 2.11 | 67 % |
| 47 m/s | 99.3 % | 2.21 | 82 % |
| 50 m/s | 91.3 % | 3.41 | 87 % |
| 53 m/s | 72.0 % | 5.62 | 93 % |
| 56 m/s | 65.3 % | 8.14 | 96 % |
| 59 m/s | 42.7 % | 11.03 | 99 % |

Entry *horizontal* speed barely matters — 83–88 % across the whole 0–15 m/s range.

## ΔV budget

The vertical channel closes exactly:

```
dVz_achieved = dv_raw − dv_clamp − dv_tilt + dv_aero − dv_gravity
```

Verified to **0.005 %** (mean |error| 0.0025 m/s over 1080 flights). Mean budget, profile 1:

| term | ΔV (m/s) |
|---|---|
| grain delivers, along body axis | **+94.3** |
| clamp waste, diverted sideways | **−27.4** |
| gravity during the burn | −17.0 |
| falling after burnout | −1.5 |
| tilt / steering | **−0.5** |
| aero credit | +2.3 |
| = speed actually killed | **50.2** |

By entry speed, clamp waste falls (35.1 → 20.0 m/s from |Vz| 35 → 59) while gravity loss
rises, and the residual speed at touchdown crosses the 3 m/s gate at about |Vz| = 53 m/s.

**Steering is the smallest term in the budget.** Perfect steering would recover 0.5 m/s
against a 5.4 m/s shortfall at the top of the envelope, so the limit cannot be a gain-tuning
problem. Clamp waste is also not a free variable: the grain always burns fully, so waste is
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
