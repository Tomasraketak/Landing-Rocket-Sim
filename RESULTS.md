# Measured results

2880 scenarios per configuration (6 × 8 entry states × 60 runs), **common random numbers** —
every configuration flies the identical scenario list, so differences are real rather than
sampling noise. Reproduce with `python3 lander_v2.py --runs 60` and
`python3 tools/make_figures.py`.

The simulation is **three-dimensional**: two TVC axes, position and velocity in x, y and z,
attitude carried as a body-axis unit vector. The roll axis is not actuated and is held at
zero — exactly, not approximately, because every torque in the model is perpendicular to the
body axis, so a vehicle with no roll rate never acquires one. Entry azimuth and wind azimuth
are drawn independently per flight.

Motor: **solid** grain with a thrust-diverting clamp. Clamping wastes impulse and cannot
extend the ~1.7 s burn.

Gates: `|vz| < 3 m/s`, `|v_horizontal| < 0.75 m/s`, `tilt < 10°`, `|ω| < 60 °/s`, and
`h < 0.25 m` (the vehicle must actually be on the ground, and not tumbling). Each is the
rotationally symmetric reading of its planar predecessor: the horizontal gate is on speed,
the attitude gate on total tilt from vertical, the rate gate on the magnitude of the angular
velocity. A vehicle drifting 0.6 m/s along each of two axes now fails a 0.75 m/s gate it
would have passed one axis at a time — so the 3-D numbers are slightly harsher by
construction. "penalty" is a smooth quadratic cost that keeps discriminating after the pass
rate saturates.

Dispersion profiles:

- **Profile 0, design** — random ignition delay U(0.1, 0.3) s plus grain variation
  (1 % impulse, 2 % burn rate). Nothing else.
- **Profile 1, full** — adds 3 m/s steady wind with 1.2 m/s gusts (τ = 0.6 s), 1.5 % dry-mass
  and 8 % Cd spread, 0.30° nozzle/CG misalignment, and the flight sensor budget: bounded
  fused-attitude error 0.5° 1σ, gyro 0.10 °/s bias + 0.20 °/s noise, altimeter 0.20 m bias +
  0.10 m noise, velocity 0.10 m/s, accelerometer 0.10 m/s².

Every disturbance that was a scalar in the plane is now a horizontal vector — wind, gusts,
nozzle misalignment, gyro bias, attitude error — with its per-axis sigma divided by √2, so
the total magnitude keeps the variance the sigmas above specify. The third dimension adds a
degree of freedom; it does not quietly double the disturbance.

---

## Control configurations

Entry envelope: **|Vz| = 20 – 55 m/s at 85 m**, horizontal speed 0 – 15 m/s at any azimuth.

| configuration | strict % | penalty | p95 \|vz\| | p95 \|v_h\| | p95 tilt |
|---|---|---|---|---|---|
| **Profile 0 — design** | | | | | |
| single-loop PID, D from d(err)/dt | 72.29 | 1.610 | 3.26 | 1.211 | 14.74° |
| single-loop PID, D from the gyro | 88.16 | 1.021 | 3.18 | 0.809 | 9.38° |
| cascade + dynamic inversion | 93.96 | 0.610 | 3.18 | 0.292 | 3.95° |
| cascade + planner + altitude ignition | **94.58** | 0.591 | 3.31 | 0.224 | 3.62° |
| **Profile 1 — full** | | | | | |
| single-loop PID, D from d(err)/dt | 1.32 | 27.388 | 5.16 | 5.705 | 64.37° |
| single-loop PID, D from the gyro | 75.62 | 1.637 | 3.88 | 1.314 | 11.35° |
| cascade + dynamic inversion | 89.48 | 1.039 | 3.87 | 0.741 | 6.75° |
| cascade + planner + altitude ignition | **90.14** | 0.932 | 3.84 | 0.726 | 5.79° |

**Read the ceiling correctly.** The residual failures live almost entirely at 50–55 m/s. From
20 to 45 m/s the shipped configuration scores 99.4–100 % under design dispersions and
91–98 % under full ones.

### What each change is worth

**D from the gyro — the single highest-value change, three lines.** `(theta_err - prev_err)/dt`
differentiates a noisy attitude estimate; 0.1° of noise at 200 Hz injects ~0.35 rad/s into D,
which after the ×10 servo scaling saturates the actuator. Under the full sensor budget the
loop collapses to **1.3 %** with p95 tilt 64.4° — tumbling. Using the measured gyro rate
recovers **1.3 % → 75.6 %**.

That collapse is worse than the 6.9 % the planar model showed, and the reason is specifically
three-dimensional: the differentiated noise now enters both channels independently, and the
attitude gate is on the total tilt, so two half-sized errors add in quadrature instead of
living in one plane.

**Cascade + dynamic inversion.** Adds **75.6 % → 89.5 %** and halves attitude error again
(11.35° → 6.75°). It also makes the gains physically meaningful — a bandwidth and a damping
ratio — because inverting the actuator removes the 230× thrust-dependent gain sweep. In 3-D
the inversion becomes `s = (b × τ)/(L·T)`, which is exact rather than a linearisation, and
**both channels share one gain pair**: the transverse inertia is identical about either axis,
so there is nothing to tune separately.

**Thrust normalisation is not a standalone change.** Applied to a single-loop PID whose
constants were tuned for the un-normalised loop it *hurts*, because rescaling the command
invalidates those constants. It is an enabler for the cascade, not a drop-in.

**Planner and altitude ignition are a compute win at performance parity.** The Illinois
warm-start solve cuts 28 trajectory projections per replan to 7.2, and altitude-triggered
ignition recovers what the corrected ignition pad costs.

---

## What the second axis cost

Almost nothing, and the reason is worth stating, because it is the difference between a
tractable flight computer and an intractable one.

**The guidance law is planar even in 3-D.** Both horizontal accelerations it applies — the
ZEV term `−v_h/t_go` and the drag credit — are anti-parallel to the horizontal velocity, so
that velocity's *direction* never changes along a projected trajectory. The 3-D commanded
direction is therefore exactly the planar solution rotated into the velocity's azimuth.
Verified as an identity to 2×10⁻¹⁶ over 200 000 states — not an approximation.

Consequences:

- the **trajectory projection stays two-dimensional**, so the planner — the expensive part —
  is untouched by the second axis;
- the 3-D guidance call costs **one extra square root** over the planar one;
- the ignition-altitude search is unchanged and still exact;
- only the attitude loop becomes vector, and that is the cheap loop.

## Where the envelope runs out

Shipped configuration (cascade + planner + altitude ignition), by entry speed at 85 m:

| entry \|Vz\| | design % | full % | p95 \|vz\| full | clamp waste | burnout | h_ign |
|---|---|---|---|---|---|---|
| 20 m/s | 99.7 | 91.1 | 2.14 | 41.3 m/s | 34 % | 21.9 m |
| 25 m/s | 99.4 | 93.6 | 2.09 | 38.9 | 42 % | 23.6 m |
| 30 m/s | 100.0 | 95.0 | 2.35 | 36.9 | 50 % | 25.9 m |
| 35 m/s | 100.0 | 95.6 | 2.26 | 34.8 | 63 % | 28.5 m |
| 40 m/s | 100.0 | 97.8 | 2.33 | 31.6 | 69 % | 31.3 m |
| 45 m/s | 100.0 | 96.4 | 2.47 | 28.5 | 79 % | 34.8 m |
| 50 m/s | 91.4 | 85.8 | 5.22 | 25.9 | 91 % | 38.6 m |
| 55 m/s | 66.1 | 65.8 | 9.41 | 22.5 | 95 % | 42.8 m |

**Only the top of the range fails.** From 20 to 45 m/s the shipped configuration scores
99.4–100 % under design dispersions. At 50 and 55 m/s clamp waste has fallen to ~22 m/s,
burnout-before-touchdown has risen to 95 %, and the grain runs out before the velocity does.

**The low end is cheap, not marginal.** At 20 m/s the vehicle discards 41 m/s of impulse it
never needs, and still lands 99.7 % of the time under design dispersions. A
minimum-ignition-altitude floor was tested and **rejected**: 22 m changes nothing, 26 m is
worth +0.34 points (within noise), and 30 m costs 1.7 points by forcing early burnout.

### Horizontal entry speed now matters — a result the planar model could not produce

| entry horizontal speed | design % | full % |
|---|---|---|
| 0 m/s | 93.5 | 93.3 |
| 3 m/s | 96.0 | 94.4 |
| 6 m/s | 95.4 | 93.5 |
| 9 m/s | 96.0 | 92.3 |
| 12 m/s | 93.3 | 88.5 |
| 15 m/s | 93.1 | 78.8 |

Under design dispersions it still barely matters — 93–96 % across the whole range, exactly
what the planar model reported. Under **full** dispersions it falls away above 12 m/s, and
the cause is specifically three-dimensional: entry azimuth and wind azimuth are drawn
independently, so the vehicle can now be asked to kill 15 m/s of drift in one direction while
the wind pushes it in another. The planar model could not represent that geometry — there,
wind and entry velocity were always collinear — so it reported the horizontal channel as
free.

It is not free. **Keep entry drift below ~12 m/s in wind**, and entry below ~45 m/s vertical.
Above the vertical limit it is a vehicle-sizing problem, not a guidance one.

## ΔV budget

The vertical channel closes exactly:

```
dVz_achieved = dv_raw − dv_clamp − dv_tilt + dv_aero − dv_gravity
```

Verified to **0.005 %** (mean |error| 0.0023 m/s over 2880 flights) — unchanged by the move
to 3-D, where the steering term becomes `T·(1 − ûz)/m`, the vertical component given away by
a tilt in *any* azimuth. Mean budget, profile 1:

| term | ΔV (m/s) |
|---|---|
| grain delivers, along body axis | **+94.2** |
| clamp waste, diverted sideways | **−32.6** |
| gravity during the burn | −17.6 |
| falling after burnout | −0.8 |
| tilt / steering | **−0.6** |
| aero credit | +1.8 |
| = speed actually killed | **45.2** |

By entry speed, clamp waste falls (41.3 → 22.5 m/s from |Vz| 20 → 55) while burnout-before-
touchdown rises from 34 % to 95 %.

**Steering is the smallest term in the budget, and the second axis did not change that.**
Perfect steering would recover 0.6 m/s against a several-m/s shortfall at the top of the
envelope, so the limit cannot be a gain-tuning problem. Clamp waste is not a free variable
either: the grain always burns fully, so waste is whatever remains after arresting the
descent. The only lever is the ignition altitude, which is bounded below by the need to
survive a weak motor and the igniter delay.

## Gain pre-calibration

`tools/precalibrate.py`, coarse-to-fine over bandwidth, damping, integral trim and a
bandwidth *schedule* on entry speed, all under common random numbers against profile 1.
Re-run on the 3-D model:

| metric | uncalibrated | calibrated | change |
|---|---|---|---|
| strict success (%) | 93.62 | 93.75 | +0.13 |
| mean penalty | 0.8644 | 0.8612 | −0.003 |
| p95 tilt (deg) | 5.76 | 6.22 | +0.45 |
| p95 \|v_h\| (m/s) | 0.681 | 0.667 | −0.014 |
| p95 \|vz\| (m/s) | 2.52 | 2.49 | −0.027 |
| tilt ΔV loss (m/s) | 0.598 | 0.595 | −0.003 |

Calibrated result: **ω_n = 8.75 rad/s, ζ = 0.9, k_i = 0, schedule slope = 0.000** — 129
candidates over 768 scenarios each, 98 s.

The three findings are the same ones the planar model produced, which is itself informative:

- The **schedule slope fits to zero.** Scheduling bandwidth on entry speed buys nothing,
  because dynamic inversion has already removed the gain variation a schedule would
  compensate for.
- **+0.13 points is well inside the noise**, and it trades p95 tilt for p95 drift under the
  penalty weighting. The shipped default stays ω_n = 9.0, ζ = 1.0, k_i = 0.
- **k_i = 0 is genuine.** With dynamic inversion the rate loop holds attitude against the
  0.30° nozzle misalignment with no integral trim at all — and that still holds with the
  misalignment now pointing in an arbitrary azimuth rather than in one plane.

Adding the second axis did not create a tuning problem. It could not: the transverse inertia
is the same about both axes, so one gain pair covers both channels by construction.

---

## Physics verification

`python3 tools/verify_3d.py` — going to 3-D rewrote every force, moment and control law as a
vector expression, and vector algebra fails silently: a sign error in one cross product
produces a plausible-looking flight that is simply wrong. Five checks pin it down.

| check | result |
|---|---|
| **planar reduction** — the second axis zeroed reproduces the validated 2-D kernel | forces 5.7e-14 N, moments 7.1e-15 N·m |
| **isotropy** — rotating the state about the vertical rotates forces and moments and changes nothing else | 8.5e-14 N, 7.1e-15 N·m |
| **no roll** — every torque perpendicular to the body axis | worst \|τ·b\|/\|τ\| = 9.9e-16 |
| **dynamic inversion** — the solved deflection produces the torque that was asked for | worst relative error 7.1e-15 |
| **ΔV identity** — flown end to end, the vertical budget closes | 0.0054 % |

The first is the regression that matters: it says the validated planar physics survived the
rewrite intact, rather than being replaced by something that merely looks plausible.

`python3 tools/smoke_test.py` covers the plant-level invariants — the motor lights, the burn
progresses, common random numbers reproduce, the ignition solve is stage-independent.

## Ideas measured and rejected

Profile 0 / profile 1 strict %, measured on the planar model and re-checked in 3-D; the
ordering is unchanged.

| idea | prof 0 | prof 1 | why it failed |
|---|---|---|---|
| Command rate + acceleration feedforward | 61.20 | 56.85 | Requires differentiating the commanded attitude twice at 200 Hz. The command is rebuilt by the planner at 10 Hz so it contains steps, and a second difference of a stepped signal is noise. Low-passing at τ = 80 ms and clamping was not enough. |
| Constant-velocity terminal descent | 80.40 | 74.63 | p95 \|vz\| blew out and a quarter of grains ran out early. Engaging on altitude alone took over at −15 m/s commanding 35 m/s² when stopping needed 72; and a `g + vz²/(2h)` floor pinned the clamp wide open as h→0. Even after gating on speed and removing the floor it lost to simply letting the plan land the vehicle. |
| 0.35 m plan altitude margin | 80.83 | 75.74 | Solving the plan to stop 0.35 m *above* the pad makes the planner **hover** there — 100 % of flights burned out hovering. Robustness belongs in the ignition altitude, not the terminal target. |
| Integral-of-horizontal-velocity wind trim | 40.37 | 39.41 | Sound reasoning (the ZEV term vanishes as v_h→0, so it cannot hold a standing tilt against wind) but the integral adds lag and parks the drift on an offset. Lost in **both** profiles. |
| ZEM/ZEV position control | 62.22 | 45.83 | Buys landing-point accuracy at the cost of vertical margin, and the gates never score landing position. Enable only with a landing-accuracy requirement (`OPT_POSCTL`). |
| Bandwidth schedule on entry speed | — | — | Slope fits to 0.000; dynamic inversion already removed what it would compensate. |

## Sensitivity

Feeding the controller an aero feedforward moment arm wrong by 1.71× changes strict success
by well under a point in either profile — i.e. nothing. Once the rate loop is in place it
rejects the residual torque regardless. Feedforward gain accuracy matters most when the
feedback is weak.

## Figures

All in `figures/`, regenerated by `python3 tools/make_figures.py`:

| figure | what it shows |
|---|---|
| `fig1_success_envelope.png` | success across the entry grid, both profiles |
| `fig2_controller_comparison.png` | strict %, p95 tilt, p95 \|v_h\| per configuration |
| `fig3_touchdown_dispersion.png` | touchdown velocities against the gate box |
| `fig4_single_flight.png` | one flight: altitude, speed, tilt, both servos, thrust |
| `fig5_impulse_limit.png` | success and p95 \|vz\| vs entry speed |
| `fig6_monte_carlo_bundle.png` | 200 flights overlaid, coloured by outcome |
| `fig7_deltav_budget.png` | ΔV waterfall and loss breakdown vs entry speed |
| `fig8_three_axis.png` | ground tracks, attitude seen down the body axis, both gimbal channels |
