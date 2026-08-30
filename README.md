# Landing-Rocket-Sim

Monte Carlo simulation and guidance development for a **thrust-vector-controlled model
rocket that lands propulsively** — a hoverslam / "suicide burn".

Full **three-dimensional** flight: two TVC axes, position and velocity in x, y and z, attitude
carried as two body-fixed unit vectors. The airframe **rolls**, at up to 90 °/s, with no
actuator to stop it.

Author: Tomas Michal · Project: Space Carrots RL Lander Physics Suite

> ### ⚠️ Static-fire update: the measured motor does not close this vehicle
>
> The landing motor was measured on a stand. It delivers **120.41 N peak
> (not 230), 222 N·s (not 287), over 2.73 s (not 1.75), after a 1.25–1.80 s
> igniter delay (not 0.10–0.30 s)**.
>
> With that motor the vehicle **cannot fly the 20–55 m/s @ 85 m envelope** —
> best cell is ~50 % at 20 m/s, and everything above 35 m/s is 0 % at every
> entry altitude tested. The motor can arrest at most ~48 m/s ideally, and the
> ±0.275 s igniter spread is ±13 m of ignition altitude on a ~50 m budget.
>
> The two limits are separable and only one is the motor: the **low end is
> capped by the igniter spread** (removing it takes 20 m/s from 38 % to 83 %),
> the **top end by impulse** (0 % even with a perfect igniter). Full analysis
> and what would fix it: **[RESULTS.md](RESULTS.md#what-the-static-fire-changed)**.
>
> The controller results below remain valid as controller *comparisons* — every
> configuration flew the same plant — but the absolute landing rates in them
> were produced against the placeholder motor.

![Landing success across the entry envelope](figures/fig1_success_envelope.png)

---

## The vehicle

Two solid motors. The **launch** motor sits at the fin end and is spent before this scenario
begins. The **landing** motor lives under the nose cone: it points up during ascent and down
during descent, because the fins make the airframe fall **nose-first**. Its throttle is a
**thrust-diverting clamp** that splits exhaust symmetrically to both sides, cutting axial
thrust without producing a net side force.

Three consequences drive the whole design:

- The nose is the leading end during the burn, so the gimbal sits **below the CG** and
  behaves exactly like a tail-mounted motor.
- The fins trail above, so the CP is **aft of the CG**: the airframe is statically stable
  nose-down and weathercocks into the relative wind. That is the disturbance the TVC fights.
- The clamp cannot slow the grain down. **Diverted impulse is lost**, and part throttle does
  not extend the ~1.7 s burn. Burn duration is a hard constraint.

| parameter | value |
|---|---|
| airframe | 1.40 m long, 105 mm diameter, CG near mid-body |
| mass | 3.20 kg wet, 2.87 kg dry (0.330 kg grain) |
| landing motor (**measured**) | 222 N·s, 120.41 N peak, 2.73 s burn |
| igniter delay (**measured**) | 1.25–1.80 s, command to thrust onset |
| instantaneous thrust scatter (**measured**) | up to ±25 % |
| gimbal arm (CG → nose nozzle) | 0.70 m |
| CP arm (CG → centre of pressure, aft) | 0.35 m |
| TVC | two axes, ±5° nozzle via ±10° servo, 2:1 linkage |
| clamp range | 10 % – 100 % of axial thrust |

**Two gimbal axes, three rotational degrees of freedom, and the third one spins.** The nozzle
deflects about two perpendicular axes. Roll about the vehicle's own long axis has **no
actuator** — fin control is future work — so the airframe simply rotates at whatever rate it
inherited from ascent and separation, modelled as U(0, 90) °/s in either direction.

Nothing here produces a roll torque (the gimbal moment is `(−L·b) × F`, the aero moment is
`L_CP·(b × F_n)`, both perpendicular to the body axis), so that rate is **constant for the
whole burn** — the conservative reading, since a real uncanted airframe has some
skin-friction roll damping.

Two consequences, both handled:

- **the servo axes rotate with the vehicle.** They are bolted to it. A controller that
  assumed they were anchored to the world would steer into the wrong mixture of channels —
  smoothly, with no symptom but a landing in the wrong place. Attitude is therefore carried as
  *two* body-fixed unit vectors: the thrust axis `b` and a transverse reference axis `g` that
  marks the roll orientation.
- **the spin couples the two channels gyroscopically**, and the attitude loop cancels that
  with one cross product.

Measured, roll costs **nothing**: 90.45 % with it against 89.44 % without, on 2880 scenarios
each. See [RESULTS.md](RESULTS.md#what-the-rolling-airframe-costs).

## The problem

Entry at **85 m altitude, already falling**: **20–55 m/s down**, 0–15 m/s sideways at any
azimuth — both figures are the speeds *at 85 m*, where the scenario begins. One motor, one
shot. Light it at the right altitude, clamp it, and gimbal it so the vehicle touches down
inside all five gates:

| gate | limit |
|---|---|
| vertical velocity | \|vz\| < 3 m/s |
| horizontal speed | \|v_h\| < 0.75 m/s |
| tilt from vertical | < 10° |
| angular rate | \|ω\| < 60 °/s |
| actually on the ground | h < 0.25 m |

Each gate is the rotationally symmetric reading of its planar predecessor — on the *magnitude*
of the drift, the tilt and the rotation rate, in any direction. That makes them slightly
harder than one-axis gates: 0.6 m/s of drift along each of two axes now fails a 0.75 m/s
limit that either axis alone would pass.

Guidance runs in real time on an **RP2350** (Pico 2 W); sensor fusion (baro + gyro + UWB +
GPS + accel + LiDAR) runs on a second RP2350.

---

## Results

2880 scenarios per configuration (6 × 8 entry states × 60 runs), **common random
numbers** — every configuration flies the
identical scenario list, so differences are real rather than sampling noise.

Two dispersion profiles. **Design**: random ignition delay U(0.1, 0.3) s plus grain
variation. **Full**: adds 3 m/s wind with gusts, mass and Cd spread, 0.30° nozzle
misalignment, and the flight sensor error budget.

| control configuration | design | full | p95 tilt | p95 \|v_h\| |
|---|---|---|---|---|
| single-loop PID, D from d(err)/dt | 72.2 % | 1.5 % | 15.0° / 63.8° | 1.15 / 5.53 |
| single-loop PID, **D from the gyro** | 88.9 % | 74.6 % | 9.4° / 11.2° | 0.74 / 1.29 |
| cascade + dynamic inversion | 93.7 % | 90.0 % | 3.9° / 6.1° | 0.27 / 0.69 |
| **cascade + planner + altitude ignition** | **94.7 %** | **90.5 %** | 3.7° / 6.0° | 0.22 / 0.68 |

![What each control change is worth](figures/fig2_controller_comparison.png)

**Taking the derivative from the gyro is the single highest-value change, and it is three
lines.** Computing D as `(theta_err - prev_err)/dt` differentiates a *noisy attitude
estimate*: 0.1° of attitude noise at 200 Hz injects ~0.35 rad/s into the D path, which after
the ×10 servo scaling saturates the actuator. Under the full sensor budget that collapses the
loop to 1.5 % with a 95th-percentile tilt of 64° — the vehicle tumbles. The gyro rate is
already measured; using it costs nothing and recovers **1.5 % → 74.6 %**.

In three dimensions the failure is worse than in the plane, because the differentiated noise
enters both channels independently and the gate is on the *total* tilt: two half-sized errors
add in quadrature rather than staying in one plane.

The cascade then adds **74.6 % → 90.0 %** and halves attitude error again.

### Where the vehicle actually touches down

![Touchdown dispersion](figures/fig3_touchdown_dispersion.png)

Horizontal control is comfortably inside its gate. The vertical tail comes entirely from the
top of the entry range, where the grain burns out before the descent is arrested — not from
control error. See the ΔV budget below.

### A single flight

![A single landing](figures/fig4_single_flight.png)

---

## Where the envelope runs out

![The impulse limit](figures/fig5_impulse_limit.png)

Success is essentially flat from 20 to 45 m/s and then falls off a cliff:

| entry \|Vz\| at 85 m | design | full | p95 \|vz\| (full) | clamp waste | burnout | ignition |
|---|---|---|---|---|---|---|
| 20 m/s | 100.0 % | 95.8 % | 2.2 m/s | 41.4 m/s | 39 % | 22.1 m |
| 25 m/s | 99.7 % | 93.9 % | 2.2 m/s | 39.0 | 43 % | 24.0 m |
| 30 m/s | 100.0 % | 98.1 % | 2.3 m/s | 37.0 | 51 % | 26.0 m |
| 35 m/s | 100.0 % | 95.3 % | 2.3 m/s | 34.8 | 58 % | 28.4 m |
| 40 m/s | 100.0 % | 96.4 % | 2.3 m/s | 31.7 | 68 % | 31.5 m |
| 45 m/s | 99.7 % | 94.2 % | 2.5 m/s | 28.5 | 81 % | 34.9 m |
| 50 m/s | 92.2 % | 87.5 % | 5.2 m/s | 25.9 | 89 % | 38.3 m |
| 55 m/s | 66.1 % | 62.5 % | 9.6 m/s | 22.5 | 93 % | 42.9 m |

**The whole 20–45 m/s band is a solved problem** — 99.4–100 % under design dispersions. Only
the top two rows fall away, and they fall for one reason: clamp waste has dropped to ~22 m/s,
burnout-before-touchdown has climbed to 93 %, and the grain simply runs out before the
velocity does.

The low end is cheap, not marginal: at 20 m/s the vehicle throws away 41 m/s of impulse it
never needs and still lands 100 % of the time under design dispersions.

**Horizontal entry speed is not free, and only 3-D shows it.** Under design dispersions it
barely matters (93–98 % across 0–15 m/s), which is what the planar model reported. Under
full dispersions it drops to **82.5 % at 15 m/s** — because entry azimuth and
wind azimuth are now drawn independently, so the vehicle can be asked to kill 15 m/s of drift
in one direction while the wind pushes it in another. A planar model cannot represent that
geometry at all: there, wind and entry velocity are always collinear. Keep entry drift below
~12 m/s in wind.

### ΔV budget — where the impulse goes

![ΔV budget](figures/fig7_deltav_budget.png)

The vertical channel closes exactly:

```
dVz_achieved  =  dv_raw − dv_clamp − dv_tilt + dv_aero − dv_gravity
```

Verified to **0.005 %** over 2880 flights. In 3-D the steering term becomes `T·(1 − ûz)/m` —
the vertical component given away by a tilt in *any* azimuth. Mean budget:

| term | ΔV | what it is |
|---|---|---|
| grain delivers, along body axis | **+94.2 m/s** | everything the propellant can give |
| clamp waste | **−32.6** | diverted sideways, unrecoverable |
| gravity during the burn | −17.6 | g × burn duration |
| falling after burnout | −0.8 | motor done, vehicle still descending |
| **tilt / steering** | **−0.6** | the cost of pointing the thrust off-vertical |
| aero credit | +1.8 | drag helps decelerate |
| = speed actually killed | **45.2** | |

**Steering is the smallest term in the budget, and adding a second axis did not change that.**
That settles a natural hypothesis: the envelope limit is *not* caused by suboptimal TVC gains.
Perfect steering would recover 0.6 m/s against a several-m/s shortfall at the top of the
envelope. The limit is propulsive.

Usable ΔV is 77 m/s once gravity loss is paid, against ~59 m/s of speed at the burn altitude
for a 55 m/s entry. That margin is consumed by clamp waste — and clamp waste is not a free
variable: the grain always burns fully, so waste is whatever is left after arresting the
descent. The only lever on it is the ignition altitude, which is bounded below by the need to
survive a weak motor and the igniter delay.

**Practical options:** keep entry below ~45 m/s at 85 m and the problem is solved. If the top
of the range must be flown, it needs a vehicle change — a larger landing motor or a slower
entry (lower deployment, more drag, a drogue) — not a guidance change.

### Monte Carlo overview

![Monte Carlo bundle](figures/fig6_monte_carlo_bundle.png)

### Three dimensions

![Two TVC axes](figures/fig8_three_axis.png)

Ground tracks radiate in every azimuth because entry and wind directions are drawn per
flight. The middle panel is the attitude excursion seen looking down the vehicle's own axis —
a 2-D path inside a circular gate, which is what the attitude problem is once roll is split
off. The right panel shows both gimbal channels on one rolling flight: the demand migrates
between them as the airframe turns underneath, which is exactly what the body-fixed gimbal
basis exists to track.

---

## How the guidance works

### Attitude control

An outer attitude-proportional loop feeds an inner **gyro** rate loop, with the output
converted to a nozzle angle by dynamic inversion:

Everything is a vector; there are no Euler angles anywhere in the loop. `b` is the body-axis
unit vector, `û` the commanded thrust direction, `ω` the measured rate.

```
ω_roll = ω·b                                ← the spin, uncontrollable
ω_t    = ω − ω_roll·b                       ← the part the gimbal can reach
e      = asin|b × û| · (b × û)/|b × û|      ← attitude error as a ROTATION VECTOR
k_rate = 2·ζ·ω_n
k_th   = ω_n / (2ζ)
ω_cmd  = k_th · e
α_req  = k_rate · (ω_cmd − ω_t)
τ_req  = I·α_req − τ_aero + (I_t−I_a)·ω_roll·(b × ω_t)   ← gyroscopic decoupling
s      = (b × τ_req) / (T_est · L_gimbal)   ← dynamic inversion, exact
δ₁, δ₂ = s·u₁, s·u₂                          ← the two servo commands
```

`e = b × û` is the vector form of the planar `sin(θ_cmd − θ)`: it points along the axis that
closes the error and has magnitude `sin`(error). It needs no `atan2`, has no wrap and no
gimbal lock — and because it is perpendicular to `b` by construction, the loop can never
command a roll it has no way to produce.

`u₁` and `u₂` are the two gimbal axes: an orthonormal basis of the plane perpendicular to `b`,
built by orthogonalising the **body-fixed** reference axis `g` against `b`. Because `g` turns
with the airframe, so do they — which is what a bolted-on servo actually does. The projection
onto them is exact rather than a small-angle mapping.

The roll rate is split out and **not** fed to the rate loop: the gimbal cannot make a torque
about the body axis, so asking it to would produce a deflection that does something else
instead. It is used for the gyroscopic feedforward instead, which cancels the cross-axis
coupling a spin creates. Keep that term in proportion — the precession torque is ~2 % of what
the gimbal can produce, and cancelling it is worth +0.45 points, concentrated between 45 and
75 °/s.

Closing that loop gives `ω_n² = k_rate·k_th` and `2ζω_n = k_rate`, so the two knobs are
**bandwidth and damping ratio** — physically meaningful and transferable to hardware. Both
channels share one pair: the transverse inertia is identical about either axis, so there is
nothing to tune separately.

Dynamic inversion matters more than it looks. The torque a nozzle deflection produces is
`τ = −L·T·(b × s)`, **linear in thrust**, and thrust runs from 230 N down to 10 N along the
curve times a 0.1–1.0 clamp. Mapping controller output straight to a servo angle therefore
gives an effective loop gain that sweeps by up to **230×** during one burn. Inverting the
actuator removes that dependence entirely, which is what makes a single fixed gain set valid.

Because `s` is perpendicular to `b`, that relation inverts *exactly* to `s = (b × τ)/(L·T)` —
no linearisation, and the round trip is verified to 1e-14.

### Gain pre-calibration

`tools/precalibrate.py` fits the gains on the ground under common random numbers and writes
`tvc_gains.json` for the flight computer to load. It searches bandwidth, damping, integral
trim, and a **bandwidth schedule on entry speed** (the entry state is known before ignition,
so scheduling on it is a pre-flight table lookup, not in-flight adaptation).

Calibrated result: **ω_n = 8.75 rad/s, ζ = 0.9, k_i = 0, schedule slope = 0.000** — 129
candidates over 768 scenarios each.

Two honest findings from the calibration:

- The **schedule slope fits to zero** — bandwidth scheduling on entry speed buys nothing
  here, because dynamic inversion has already removed the gain variation that a schedule
  would otherwise compensate.
- Calibration is worth **+0.13 points** of strict success (well inside the noise) and moves
  tilt ΔV loss by 0.003 m/s. The shipped default stays **ω_n = 9.0, ζ = 1.0, k_i = 0**, which
  gives slightly better p95 tilt at equal penalty. Gains are already near-optimal; the
  calibration's value is confirming that rather than improving it.

`k_i = 0` is a real result: with dynamic inversion the rate loop holds attitude against the
0.30° nozzle misalignment without integral trim — and that still holds now the misalignment
points in an arbitrary azimuth rather than in one plane.

Adding the second axis created no tuning problem, and could not have: the transverse inertia
is identical about both axes, so one gain pair covers both channels by construction.

### Guidance law

```
t_go = 2h / |vz|
a_z  = |vz|/t_go + g
a_h  = −v_h / t_go        ← horizontal, a vector
```

For a terminal *velocity* constraint with free final position, `a = −v/t_go` is the
minimum-effort solution, so the gain of 1 is correct rather than tunable. The law also
credits the drag already decelerating the vehicle, which stops it over-tilting.

**The law stays planar in 3-D, and that is a result rather than a shortcut.** Both horizontal
terms — the ZEV demand and the drag credit — are anti-parallel to the horizontal velocity, so
its *direction* never changes along a projected trajectory. The 3-D command is therefore
exactly the planar solution rotated into that azimuth (verified as an identity to 2e-16 over
200 000 states). So the second TVC axis costs the guidance one extra square root, and costs
the trajectory projection — the expensive part — nothing at all.

### Throttle planning

A receding-horizon planner replanning at 10 Hz. One scalar `p ∈ [0, 4]` fills four clamp
segments **backwards from burnout**, so low `p` means "coast, then slam" — the right shape
for a fuel-optimal burn, and monotone in `p`, which is what makes a 1-D root find valid.

The root find is a safeguarded false-position (Illinois) solve with a warm start from the
previous replan: **7.2 trajectory projections per replan** instead of a fixed 28. The
planner's projection and the plant call **one shared guidance function**, so a plan can never
be computed for a tilt law different from the one actually flown.

The projection is **two-dimensional even though the vehicle flies in three**, for the reason
given under the guidance law: the horizontal velocity's direction is invariant along a
projected trajectory, so the whole problem lives in the vertical plane containing it. The
second TVC axis adds nothing to the planner's cost.

### Ignition

Ignition is triggered on **predicted altitude**, not on a clock time: the igniter fires when
the altitude one mean-delay ahead reaches the target. The altitude pad then only has to cover
the delay *spread* (±0.1 s) instead of the worst case (0.3 s). Worth **+3.0 points**, with
the gain concentrated at the high end of the envelope where margin is thinnest.

The pad must cover the worst case in the *other* direction, though: a hoverslam is
asymmetric. Igniting too high is recoverable by clamping down; igniting too low is not
recoverable at all.

---

## Repository layout

| path | what it is |
|---|---|
| `lander_v2.py` | Plant, guidance, controller, Monte Carlo driver |
| `RESULTS.md` | Full measured results, both profiles, ideas measured and rejected |
| `figures/` | The plots above, regenerated by `tools/make_figures.py` |
| `tvc_gains.json` | Calibrated gain table for the flight computer |
| `docs/PHYSICS_REVIEW.md` | Physics model, every claim backed by a number |
| `docs/IMPROVEMENTS.md` | Each control design decision and what it measured |
| `docs/EMBEDDED.md` | RP2350 cycle budget and flight-port checklist |
| `tools/smoke_test.py` | Model invariants — run before trusting any Monte Carlo |
| `tools/precalibrate.py` | Fits the TVC gains and writes `tvc_gains.json` |
| `tools/verify_physics.py` | Reproduces every number in the physics review |
| `tools/verify_3d.py` | Pins the 3-D vector plant to the planar model it generalises |
| `tools/entry_envelope.py` | Sweeps entry altitude — what the measured motor actually needs |
| `tools/embedded_cost.py` | RP2350 cost model with measured solver iteration counts |
| `tools/make_figures.py` | Regenerates `figures/` from live runs |
| `LandingRocketPIDoptim_MonteCarlo.py` | Standalone coarse-to-fine PID grid-search study |

## Running it

```bash
pip install -r requirements.txt

python3 tools/smoke_test.py        # ~40 s  · model invariants must all pass
python3 tools/verify_3d.py         # ~40 s  · 3-D physics vs the planar model
python3 tools/entry_envelope.py    # ~5 min · what entry altitude the motor needs
python3 lander_v2.py --quick       # ~1 min · staged comparison, small sample
python3 lander_v2.py --runs 60     # ~3 min · full 2880-scenario comparison
python3 tools/precalibrate.py      # ~2 min · fit the gains, write tvc_gains.json
python3 tools/make_figures.py      # ~5 min · regenerate every figure above
python3 tools/embedded_cost.py     # RP2350 budget
python3 tools/verify_physics.py    # reproduce the physics review
```

Numba JIT-compiles on first use (~20 s), then caches.

---

## Fitting on the RP2350

Dual Cortex-M33 at 150 MHz with a **single-precision** FPU — `double` is software-emulated
and 10–50× slower, so the flight port is `float32` throughout.

| workload | cost | duty |
|---|---|---|
| planner at 10 Hz, optimised | 0.49 ms per replan | **0.5 %** |
| two-axis attitude loop at 200 Hz | 1.4 µs per tick | **0.03 %** |

A fixed 25-iteration bisection in the angle form would instead cost 19 ms per replan
(**19 % duty**, in a burst every 100 ms). Three changes account for the difference: the
Illinois warm start (6× fewer projections), carrying the thrust direction as a normalised
vector instead of an angle (removes `atan2` and both `sin`/`cos` from the inner loop, 2.9×
cheaper per step), and RK2 at a coarser step.

**The second TVC axis costs the planner nothing**, because the projection stays planar (see
the guidance law above), and it costs the attitude loop *negative* cycles: carrying attitude
as a unit vector rather than an angle removes two trig calls, which more than pays for the
extra cross products. Full budget and the port checklist in
[docs/EMBEDDED.md](docs/EMBEDDED.md).

The one-shot ignition-altitude solve costs 46 ms and must never run inside the control loop —
precompute it as a 2-D table in flash (a 9 × 13 float32 table is 468 bytes).

---

## Model fidelity

The plant is deliberately harsher than the vehicle's specification, so that margin is visible
rather than assumed. Full derivations and numbers in
[docs/PHYSICS_REVIEW.md](docs/PHYSICS_REVIEW.md).

- **Solid grain on a time clock**, with mass flow following **raw** thrust — the grain
  regresses at full rate whatever the clamp is doing. Burn *duration* is dispersed, because
  burn rate varies strongly with propellant temperature: a hotter grain gives the same
  impulse in a shorter, taller curve.
- **Aero normal force in both balances.** The same force that pitches the vehicle also pushes
  it sideways; omitting the translational term is worth ~1.3 m/s of horizontal velocity per
  burn at 5° AoA, larger than the 0.75 m/s gate.
- **Physically scaled pitch damping**, derived from `C_Nα`, arm and dynamic pressure rather
  than a fitted constant.
- **Coupled drag** in the descent predictor; a decoupled 1-D law over-predicts horizontal
  velocity at ignition by up to 9 %.
- **Full 3-D rigid-body rotation including roll**, integrated as Euler's equations for an
  axisymmetric body — transverse components against `I_t`, the roll component against `I_a`,
  with the gyroscopic term `(I_t − I_a)·ω_roll·(b × ω_t)`. Both body axes advance as
  `db/dt = ω × b`, `dg/dt = ω × g`, with `g` re-orthogonalised against `b` and both
  renormalised each step so the frame stays a frame.
- **Aero damping acts on the transverse rate only.** It comes from the fins seeing a local
  angle of attack as the body pitches; rolling about the long axis presents them with none, so
  an uncanted airframe has almost no aero roll damping. Applying the transverse coefficient to
  the roll axis would quietly brake the spin and flatter the controller.
- **Disturbances are horizontal vectors**, not scalars: wind, gusts, nozzle misalignment, gyro
  bias and attitude error all have an independently drawn azimuth. Per-axis sigmas are divided
  by √2 so the total magnitude keeps the specified variance.
- **Correlated motor dispersion.** Independent per-knot perturbation of a thrust curve
  averages out — ±10 % per point yields only 2.1 % total-impulse spread — so impulse and burn
  rate are dispersed as correlated scale factors instead.
- **Common random numbers** everywhere, seeded and reproducible. Independent noise per
  candidate gives ±5.5 % sampling noise at 162 flights, far larger than the gap between good
  candidates, which makes any resulting ranking mostly an RNG lottery.
- Wind and gusts, mass and Cd spread, nozzle/CG misalignment, servo quantisation, and the
  full fused-sensor error budget.

### Honesty flag

A simulated controller can easily be handed information the flight computer will not have.
The ladder above deliberately keeps two such advantages so that algorithm-vs-algorithm
comparisons stay clean: knowledge of the realised grain and a noise-free vehicle state. Both
are removed in a separately reported `HONEST` run, where thrust is inferred from the IMU and
guidance runs on the noisy nav solution. Stripped of both, the final configuration remains
capped by the same impulse limit rather than by the controller.

---

## Known limitations

- **Roll is flown but not controlled.** The airframe spins at up to 90 °/s and the guidance
  handles it — the gimbal axes track the airframe and the gyroscopic coupling is cancelled —
  but nothing can change the rate. Fin control is future work. A vehicle arriving with more
  than 90 °/s is outside what has been tested, and one that is *accelerating* in roll (a
  canted fin, say) is outside what is modelled at all: the model has no roll torque in it.
- **Roll damping is set to zero**, which holds the spin at its entry value for the whole burn.
  Real skin friction would bleed some off, so this is the pessimistic choice, but it has not
  been calibrated against a measurement.
- The gates score velocity and attitude, not **landing position**. ZEM/ZEV position control
  is implemented (`OPT_POSCTL`) but off by default: it costs vertical margin for something
  the gates do not measure.
- **CG travel is not modelled.** The grain sits in the nose, so as it burns the CG moves aft
  and the gimbal arm grows by up to ~10 %. Inertia scales with mass; the arms are fixed.
- **Servo backlash and transport delay** are absent (quantisation, rate and acceleration
  limits are modelled).
- Inside the feasible envelope the success rate saturates, so uniform sampling can no longer
  resolve anything there. Estimating a 10⁻³ failure probability needs importance sampling
  toward the tails.
- Wind is **rejected, not estimated**. With UWB/GPS ground velocity and accelerometer specific
  force it could be identified directly and fed forward.
- The impulse limit is a **vehicle sizing** conclusion and deserves its own trade study
  (entry speed vs motor impulse vs clamp waste), which this repository does not yet contain.
