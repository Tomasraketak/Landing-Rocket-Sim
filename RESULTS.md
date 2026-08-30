# Measured results

> ## ⚠️ THE MEASURED MOTOR DOES NOT CLOSE THIS VEHICLE
>
> Every number below the next section was produced with a **placeholder** motor:
> 230 N peak, 1.75 s burn, 287 N·s, and a 0.10–0.30 s igniter. The static fire
> measured **120.41 N peak, 2.73 s, 222 N·s, and a 1.25–1.80 s igniter**. The
> vehicle cannot fly the 20–55 m/s @ 85 m envelope with that motor — not
> marginally, not at any entry altitude tested. Best cell is ~50 % at 20 m/s;
> everything above 35 m/s is 0 %.
>
> **[Read "What the static fire changed" first.](#what-the-static-fire-changed)**
> The controller results further down are still valid *as controller
> comparisons* — they were all flown against the same plant — but the absolute
> landing rates describe a vehicle that does not exist.


2880 scenarios per configuration (6 × 8 entry states × 60 runs), **common random numbers** —
every configuration flies the identical scenario list, so differences are real rather than
sampling noise. Reproduce with `python3 lander_v2.py --runs 60` and
`python3 tools/make_figures.py`.

---

## What the static fire changed

The landing motor was measured on a stand. The curve it produced is not the one
the envelope was sized against.

| | placeholder | **measured** | |
|---|---|---|---|
| peak thrust | 230 N | **120.41 N** | −48 % |
| total impulse | 286.8 N·s | **222.2 N·s** | −23 % |
| burn duration | 1.75 s | **2.73 s** | +56 % |
| igniter delay | 0.10–0.30 s | **1.25–1.80 s** | ×7 |
| thrust/weight at peak | 7.3 | **3.8** | |
| peak net deceleration | 62 m/s² | **27.8 m/s²** | |

Plus a new one the stand reported directly: the delivered thrust wanders up to
**±25 %** of the nominal curve at any moment. That is modelled as a bounded
Ornstein–Uhlenbeck deviation (σ = 12.5 %, τ = 0.10 s), not white noise — white
noise at the 2 kHz plant rate would average away inside one control tick and
prove nothing.

### The vehicle no longer closes

Shipped configuration, 1200 flights per cell, both dispersion profiles:

| entry altitude | overall | 20 | 25 | 30 | 35 | 40 | 45 | 50 | 55 m/s |
|---|---|---|---|---|---|---|---|---|---|
| 85 m (spec) | 12.9 % | **50.7** | 45.3 | 7.3 | 0 | 0 | 0 | 0 | 0 |
| 100 m | 15.1 % | 36.7 | 38.0 | 32.7 | 13.3 | 0 | 0 | 0 | 0 |
| 110 m | 15.4 % | 34.0 | 31.3 | 25.3 | 26.7 | 6.0 | 0 | 0 | 0 |
| 120 m | 13.2 % | 31.3 | 27.3 | 22.7 | 11.3 | 10.0 | 2.7 | 0 | 0 |
| 130 m | 11.9 % | 30.0 | 24.7 | 21.3 | 3.3 | 9.3 | 4.7 | 2.0 | 0 |

Raising the entry altitude does not rescue it — it trades the bottom of the
envelope for the middle and drives the burn-out-at-altitude rate from 3 % to
41 %.

### Why, in one calculation that does not involve the guidance

Integrating the measured curve at full throttle from ignition, with no clamp
waste and no drag:

```
ideal ΔV = I / m_avg − g·t_burn = 222.2/3.04 − 9.81×2.73 = 46.4 m/s
```

So **the motor can arrest at most ~48 m/s**, and only if touchdown coincides
exactly with burnout. Arresting 46 m/s takes 53 m of altitude. To be at 53 m
doing 46 m/s, the igniter must be commanded 1.525 s earlier — at **112 m, doing
31 m/s**.

That is the entry state this motor wants, with *zero* margin. The specification
is 85 m at 20–55 m/s.

### Two separate limits, and only one of them is the motor

Isolating the igniter delay spread by collapsing it while holding the mean:

| igniter spread | overall (100 m) | at 20 m/s | at 25 | at 30 |
|---|---|---|---|---|
| measured, 0.55 s | 15.2 % | 38.3 % | 38.3 % | 28.3 % |
| halved, 0.275 s | 20.8 % | 68.3 % | 50.0 % | 46.7 % |
| removed, 0 s | 27.1 % | **83.3 %** | **73.3 %** | **60.0 %** |

- **The low end (20–30 m/s) is limited by the igniter SPREAD, not the motor.**
  ±0.275 s is ±13 m of ignition altitude on a ~50 m stopping budget — ±24 %.
  Halving it takes 20 m/s from 38 % to 68 %; removing it, to 83 %.
- **The top end (35 m/s and above) is limited by impulse and nothing else.** It
  is 0 % even with a perfect igniter. No guidance change reaches it.

### What would fix it, in order of leverage

1. **Tighten the igniter spread.** The *mean* delay is compensable — the guidance
   simply leads by it. The *spread* is not, and it is what turns "should work at
   20–30 m/s" into "works half the time". This is the cheapest fix by a wide
   margin.
2. **More impulse.** To reach 45 m/s entry the motor needs roughly 1.5× the
   impulse it has, or the same impulse in a shorter, taller curve.
3. **Enter higher and slower.** The delay forces a *high* entry (≥ ~110 m) while
   the impulse forces a *slow* one (≤ ~30 m/s). Both at once means more drag on
   the way down — a drogue, or more fin area.

### One change the measurement forced in the guidance

**The ignition pad is now centred, not biased high.** The old pad deliberately
erred high, because a hoverslam used to be asymmetric: igniting too high was
recoverable by clamping down, igniting too low was not. That held at a
thrust/weight of 7.3 with a 1.75 s burn.

It no longer holds. The measured burn is 2.73 s, cannot be shortened, and its
tail falls below vehicle weight for the last ~13 % of the curve; at a
thrust/weight of 3.8 the clamp cannot stretch the schedule far. Light high and
the vehicle arrests *at altitude* with no motor left, then falls the rest of the
way — which is exactly what the telemetry shows: a clean arrest to −0.8 m/s at
**22 m**, then burnout and a 22 m drop onto the pad at −18 m/s.

Measured over 480 flights from 120 m: **6.5 % biased high, 14.2 % centred.**
`OPT_IGNPAD_HIGH` restores the old behaviour so the comparison stays
reproducible.

### Assumptions to confirm

- **Propellant mass is still assumed to be 0.330 kg.** The stand measured thrust,
  not grain mass. With 222 N·s that implies an Isp of 68.6 s, which is low; if the
  real grain is lighter the vehicle gets lighter faster and does slightly better.
  It sets the 10 % mass drop over the burn, so it is a second-order effect — but
  it is an assumption, not a measurement.
- The sub-5 % ends of the curve are a **linear extrapolation** of the measured
  5–10 % segments; the stand did not resolve below 5 %. They carry 0.35 N·s
  between them, 0.16 % of the total.

Reproduce all of this with `python3 tools/entry_envelope.py`.

---

## Controller results (placeholder-motor plant)

The simulation is **three-dimensional and the airframe rolls**: two TVC axes, position and
velocity in x, y and z, attitude carried as two body-fixed unit vectors — the thrust axis and
a transverse reference axis that marks the roll orientation.

**Roll has no actuator.** Fin control is future work, so the vehicle simply spins at whatever
rate it inherited, drawn per flight as U(0, 90) °/s in either direction with a random initial
phase. Nothing in the model produces a roll torque — the gimbal moment is `(−L·b) × F` and the
aero moment is `L_CP·(b × F_n)`, both perpendicular to the body axis — so that rate is constant
for the whole burn. That is the conservative reading: a real uncanted airframe has some
skin-friction roll damping that would bleed it off.

Entry azimuth and wind azimuth are drawn independently per flight.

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

- **Profile 0, design** — random ignition delay U(0.1, 0.3) s, grain variation (1 % impulse,
  2 % burn rate), and roll. Nothing else.
- **Profile 1, full** — adds 3 m/s steady wind with 1.2 m/s gusts (τ = 0.6 s), 1.5 % dry-mass
  and 8 % Cd spread, 0.30° nozzle/CG misalignment, and the flight sensor budget: bounded
  fused-attitude error 0.5° 1σ, gyro 0.10 °/s bias + 0.20 °/s noise, altimeter 0.20 m bias +
  0.10 m noise, velocity 0.10 m/s, accelerometer 0.10 m/s².
- **Profile 2, ablation** — profile 1 with the airframe held in yaw, so the cost of the spin
  is a subtraction rather than an argument. Profiles 3 and 4 are the same pair with the nozzle
  misalignment removed.

Roll is in both flight profiles. It is a property of the environment the vehicle is specified
to fly in, not a sensor error or a manufacturing tolerance, so leaving it out of the "design"
case would describe a vehicle nobody is going to launch.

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
| single-loop PID, D from d(err)/dt | 72.22 | 1.593 | 3.55 | 1.145 | 14.97° |
| single-loop PID, D from the gyro | 88.89 | 1.019 | 3.45 | 0.736 | 9.40° |
| cascade + dynamic inversion | 93.68 | 0.619 | 3.46 | 0.273 | 3.90° |
| cascade + planner + altitude ignition | **94.72** | 0.600 | 3.23 | 0.221 | 3.70° |
| **Profile 1 — full** | | | | | |
| single-loop PID, D from d(err)/dt | 1.49 | 27.623 | 5.18 | 5.529 | 63.83° |
| single-loop PID, D from the gyro | 74.58 | 1.626 | 4.08 | 1.293 | 11.20° |
| cascade + dynamic inversion | 90.00 | 1.001 | 4.10 | 0.692 | 6.14° |
| cascade + planner + altitude ignition | **90.45** | 0.949 | 4.34 | 0.678 | 5.95° |

**Read the ceiling correctly.** The residual failures live almost entirely at 50–55 m/s. From
20 to 45 m/s the shipped configuration scores 99.4–100 % under design dispersions and
91–98 % under full ones.

### What each change is worth

**D from the gyro — the single highest-value change, three lines.** `(theta_err - prev_err)/dt`
differentiates a noisy attitude estimate; 0.1° of noise at 200 Hz injects ~0.35 rad/s into D,
which after the ×10 servo scaling saturates the actuator. Under the full sensor budget the
loop collapses to **1.5 %** with p95 tilt 63.8° — tumbling. Using the measured gyro rate
recovers **1.5 % → 74.6 %**.

That collapse is worse than the 6.9 % the planar model showed, and the reason is specifically
three-dimensional: the differentiated noise now enters both channels independently, and the
attitude gate is on the total tilt, so two half-sized errors add in quadrature instead of
living in one plane.

**Cascade + dynamic inversion.** Adds **74.6 % → 90.0 %** and halves attitude error again
(11.20° → 6.14°). It also makes the gains physically meaningful — a bandwidth and a damping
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

## What the rolling airframe costs

Nothing measurable, and the two things that had to change to get there are both cheap.

| configuration | strict % | penalty | p95 \|vz\| | p95 \|v_h\| | p95 tilt |
|---|---|---|---|---|---|
| profile 2 — full, **no roll** | 89.44 | 0.951 | 4.36 | 0.711 | 5.99° |
| profile 1 — full, **roll 0–90 °/s** | **90.45** | 0.949 | 4.34 | 0.678 | 5.95° |
| ...same, gyroscopic decoupling **off** | 90.00 | 0.951 | 4.34 | 0.701 | 5.95° |

2880 scenarios per cell under common random numbers; 1σ on a ~90 % rate at that sample size is
0.56 points.

**The rolling vehicle scores +1.0 points better than the held one.** That is only ~1.8σ, so
treat it as "no cost" rather than as a benefit — but it is the right sign, and the mechanism is
testable. A rolling airframe averages out **body-fixed** errors: the nozzle misalignment, the
gyro bias and the fused-attitude offset all rotate in the world frame as the vehicle turns, and
their effect integrates toward zero. Ablating the nozzle bias (profiles 3 and 4) removes about
two-thirds of the advantage:

| | roll 0–90 °/s | no roll | difference |
|---|---|---|---|
| nozzle bias 0.30° | 90.45 % | 89.44 % | **+1.01** |
| nozzle bias removed | 91.91 % | 91.60 % | +0.31 |

The residual +0.31 is inside the noise and is consistent with the same averaging acting on the
gyro bias and attitude offset, which are also body-fixed. This is the ordinary reason
spin-stabilised vehicles spin.

### The two changes roll forced

**1. The gimbal axes are body-fixed, so they rotate with the airframe.** The servos are bolted
to the vehicle. A basis anchored to world x drifts away from the hardware at the roll rate, and
the only symptom is a vehicle steering somewhere other than where it meant to — no error
signal, no divergence, just a miss. The fix is to carry a second body-fixed unit vector `g`
alongside the thrust axis and build the gimbal basis by orthogonalising `g` against `b`.

**2. The spin couples the two channels gyroscopically.** For an axisymmetric body Euler's
equations reduce to

```
I_t · dω_t/dt = τ_t − (I_t − I_a) · ω_roll · (b × ω_t)
```

so a demand on one channel produces a response on the other. The attitude loop cancels it with
one cross product.

**Keep that in proportion.** The coupling is a cross-axis rate feedback of gain
`(1 − I_a/I_t)·ω_roll` ≈ 1.5 rad/s at 90 °/s, against a 9 rad/s loop bandwidth, and the
precession torque is about **2 % of what the gimbal can produce** (0.29 N·m against 14 N·m).
Measured with `OPT_NOGYRO`, the feedforward is worth **+0.45 points** overall:

| roll rate at touchdown | with decoupling | without |
|---|---|---|
| 0–15 °/s | 88.0 % | 88.2 % |
| 15–30 °/s | 92.2 % | 92.2 % |
| 30–45 °/s | 89.2 % | 88.6 % |
| 45–60 °/s | 90.8 % | 89.7 % |
| 60–75 °/s | 90.8 % | 89.8 % |
| 75–90 °/s | 91.6 % | 91.4 % |

Zero below 30 °/s and about +1.0 point in the 45–75 °/s band — the right shape for a term that
scales with roll rate. It is cheap and correctly signed, not a rescue.

**What roll does not change:** the guidance law, the trajectory projection, the planner, the
ignition table and the gain set are all untouched. One gain pair still covers both channels.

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
| 20 m/s | 100.0 | 95.8 | 2.22 | 41.4 m/s | 39 % | 22.1 m |
| 25 m/s | 99.7 | 93.9 | 2.22 | 39.0 | 43 % | 24.0 m |
| 30 m/s | 100.0 | 98.1 | 2.29 | 37.0 | 51 % | 26.0 m |
| 35 m/s | 100.0 | 95.3 | 2.33 | 34.8 | 58 % | 28.4 m |
| 40 m/s | 100.0 | 96.4 | 2.25 | 31.7 | 68 % | 31.5 m |
| 45 m/s | 99.7 | 94.2 | 2.53 | 28.5 | 81 % | 34.9 m |
| 50 m/s | 92.2 | 87.5 | 5.16 | 25.9 | 89 % | 38.3 m |
| 55 m/s | 66.1 | 62.5 | 9.61 | 22.5 | 93 % | 42.9 m |

**Only the top of the range fails.** From 20 to 45 m/s the shipped configuration scores
99.4–100 % under design dispersions. At 50 and 55 m/s clamp waste has fallen to ~22 m/s,
burnout-before-touchdown has risen to 93 %, and the grain runs out before the velocity does.

**The low end is cheap, not marginal.** At 20 m/s the vehicle discards 41 m/s of impulse it
never needs, and still lands 99.7 % of the time under design dispersions. A
minimum-ignition-altitude floor was tested and **rejected**: 22 m changes nothing, 26 m is
worth +0.34 points (within noise), and 30 m costs 1.7 points by forcing early burnout.

### Horizontal entry speed now matters — a result the planar model could not produce

| entry horizontal speed | design % | full % |
|---|---|---|
| 0 m/s | 93.3 | 91.9 |
| 3 m/s | 97.7 | 95.4 |
| 6 m/s | 94.8 | 94.0 |
| 9 m/s | 93.1 | 90.0 |
| 12 m/s | 94.4 | 89.0 |
| 15 m/s | 95.0 | 82.5 |

Under design dispersions it still barely matters — 93–98 % across the whole range, exactly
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

By entry speed, clamp waste falls (41.4 → 22.5 m/s from |Vz| 20 → 55) while burnout-before-
touchdown rises from 39 % to 93 %.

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
| **ΔV identity** — flown end to end, the vertical budget closes | 0.0053 % |
| **no roll torque** — the gimbal cannot drive the roll axis at any deflection | worst \|τ·b\|/\|τ\| = 1.9e-16 |
| **gyroscopic form** — the collapsed cross-product equals ω × (Iω) | worst relative error 6.2e-12 |
| **roll survives the flight** — the rate at touchdown is the rate at entry | max 87.5 °/s of 90 |
| **gimbal axes follow the airframe** — through a full 360° roll | worst deviation 1.6e-16 |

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

The last of the verification checks deserves a note: **a gimbal basis anchored to the world
passes every other check in the file.** It is only wrong once the airframe rotates, and the
symptom in flight would be a vehicle steering steadily off-target with no error signal to show
for it.
