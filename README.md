# Landing-Rocket-Sim

Monte Carlo simulation and guidance development for a **thrust-vector-controlled model
rocket that lands propulsively** — a hoverslam / "suicide burn".

Author: Tomas Michal · Project: Space Carrots RL Lander Physics Suite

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
| landing motor | ~287 N·s, 230 N peak, 1.70 s burn |
| gimbal arm (CG → nose nozzle) | 0.70 m |
| CP arm (CG → centre of pressure, aft) | 0.35 m |
| TVC | ±5° nozzle via ±10° servo, 2:1 linkage |
| clamp range | 10 % – 100 % of axial thrust |

## The problem

Entry at **85 m altitude, already falling**: 35–59 m/s down, 0–15 m/s sideways. One motor,
one shot. Light it at the right altitude, clamp it, and gimbal it so the vehicle touches
down inside all five gates:

| gate | limit |
|---|---|
| vertical velocity | \|vz\| < 3 m/s |
| horizontal velocity | \|vx\| < 0.75 m/s |
| attitude | \|θ\| < 10° |
| angular rate | \|ω\| < 60 °/s |
| actually on the ground | h < 0.25 m |

Guidance runs in real time on an **RP2350** (Pico 2 W); sensor fusion (baro + gyro + UWB +
GPS + accel + LiDAR) runs on a second RP2350.

---

## Results

2160 scenarios per configuration, **common random numbers** — every configuration flies the
identical scenario list, so differences are real rather than sampling noise.

Two dispersion profiles. **Design**: random ignition delay U(0.1, 0.3) s plus grain
variation. **Full**: adds 3 m/s wind with gusts, mass and Cd spread, 0.30° nozzle
misalignment, and the flight sensor error budget.

| control configuration | design | full | p95 \|θ\| | p95 \|vx\| |
|---|---|---|---|---|
| single-loop PID, D from d(err)/dt | 72.8 % | 8.0 % | 14.1° / 44.8° | 0.86 / 5.35 |
| single-loop PID, **D from the gyro** | 85.2 % | 72.6 % | 9.6° / 13.3° | 0.56 / 1.18 |
| **cascade + dynamic inversion** | **86.2 %** | **81.0 %** | 4.8° / 7.2° | 0.30 / 0.86 |
| cascade + planner + altitude ignition | 85.2 % | 80.6 % | 4.6° / 7.5° | 0.34 / 0.88 |

![What each control change is worth](figures/fig2_controller_comparison.png)

**Taking the derivative from the gyro is the single highest-value change, and it is three
lines.** Computing D as `(theta_err - prev_err)/dt` differentiates a *noisy attitude
estimate*: 0.1° of attitude noise at 200 Hz injects ~0.35 rad/s into the D path, which after
the ×10 servo scaling saturates the actuator. Under the full sensor budget that collapses the
loop to 8 % with a 95th-percentile attitude error of 45° — the vehicle tumbles. The gyro rate
is already measured; using it costs nothing and recovers **8 % → 73 %**.

The cascade then adds **73 % → 81 %** and halves attitude error again.

### Where the vehicle actually touches down

![Touchdown dispersion](figures/fig3_touchdown_dispersion.png)

Horizontal control is comfortably inside its gate. The vertical tail is **motor burnout**,
not control error — see the ΔV budget below.

### A single flight

![A single landing](figures/fig4_single_flight.png)

---

## The envelope is impulse-limited

![The impulse limit](figures/fig5_impulse_limit.png)

Success does not decay gradually — it falls off a cliff at |Vz| ≈ 47–50 m/s:

| entry \|Vz\| | strict success | p95 \|vz\| |
|---|---|---|
| 35 – 44 m/s | **100 %** | ~2.1 m/s |
| 47 m/s | 99.3 % | 2.2 m/s |
| 50 m/s | 91.3 % | 3.4 m/s |
| 53 m/s | 72.0 % | 5.6 m/s |
| 59 m/s | **42.7 %** | 11.0 m/s |

Entry *horizontal* speed barely matters (83–88 % across the whole 0–15 m/s range). Every
failure is the same failure: the grain runs out before the velocity does.

### ΔV budget — where the impulse goes

![ΔV budget](figures/fig7_deltav_budget.png)

The vertical channel closes exactly:

```
dVz_achieved  =  dv_raw − dv_clamp − dv_tilt + dv_aero − dv_gravity
```

Verified to **0.005 %** over 1080 flights. Mean budget:

| term | ΔV | what it is |
|---|---|---|
| grain delivers, along body axis | **+94.3 m/s** | everything the propellant can give |
| clamp waste | **−27.4** | diverted sideways, unrecoverable |
| gravity during the burn | −17.0 | g × burn duration |
| falling after burnout | −1.5 | motor done, vehicle still descending |
| **tilt / steering** | **−0.5** | the cost of pointing the thrust off-vertical |
| aero credit | +2.3 | drag helps decelerate |
| = speed actually killed | **50.2** | |

**Steering is the smallest term in the budget.** That settles a natural hypothesis: the
envelope limit is *not* caused by suboptimal TVC gains. Perfect steering would recover 0.5
m/s against a 5.4 m/s shortfall at the top of the envelope. The limit is propulsive.

Usable ΔV is 77 m/s once gravity loss is paid, against 62 m/s of speed at the burn altitude
for a −59 m/s entry. That margin is consumed by clamp waste — and clamp waste is not a free
variable: the grain always burns fully, so waste is whatever is left after arresting the
descent. The only lever on it is the ignition altitude, which is bounded below by the need to
survive a weak motor and the igniter delay.

**Practical options:** cap the entry envelope at |Vz| ≤ 47–50 m/s, reduce entry speed (lower
deployment, more drag, a drogue), or fit a larger landing motor.

### Monte Carlo overview

![Monte Carlo bundle](figures/fig6_monte_carlo_bundle.png)

---

## How the guidance works

### Attitude control

An outer attitude-proportional loop feeds an inner **gyro** rate loop, with the output
converted to a nozzle angle by dynamic inversion:

```
k_rate = 2·ζ·ω_n
k_th   = ω_n / (2ζ)
ω_cmd  = k_th · θ_err
α_req  = k_rate · (ω_cmd − ω_gyro)
τ_req  = I·α_req − τ_aero_estimate
sin δ  = −τ_req / (T_est · L_gimbal)        ← dynamic inversion
```

Closing that loop gives `ω_n² = k_rate·k_th` and `2ζω_n = k_rate`, so the two knobs are
**bandwidth and damping ratio** — physically meaningful and transferable to hardware.

Dynamic inversion matters more than it looks. The torque a servo command produces is
`τ = −T·sin(δ)·L`, **linear in thrust**, and thrust runs from 230 N down to 10 N along the
curve times a 0.1–1.0 clamp. Mapping controller output straight to a servo angle therefore
gives an effective loop gain that sweeps by up to **230×** during one burn. Inverting the
actuator removes that dependence entirely, which is what makes a single fixed gain set valid.

### Gain pre-calibration

`tools/precalibrate.py` fits the gains on the ground under common random numbers and writes
`tvc_gains.json` for the flight computer to load. It searches bandwidth, damping, integral
trim, and a **bandwidth schedule on entry speed** (the entry state is known before ignition,
so scheduling on it is a pre-flight table lookup, not in-flight adaptation).

Calibrated result: **ω_n = 9.5 rad/s, ζ = 0.9, k_i = 0, schedule slope = 0.000**.

Two honest findings from the calibration:

- The **schedule slope fits to zero** — bandwidth scheduling on entry speed buys nothing
  here, because dynamic inversion has already removed the gain variation that a schedule
  would otherwise compensate.
- Calibration is worth **+0.7 points** of strict success (within 1σ) and moves tilt ΔV loss
  by 0.004 m/s. The shipped default stays **ω_n = 9.0, ζ = 1.0, k_i = 0**, which gives
  slightly better p95 |θ| at equal penalty. Gains are already near-optimal; the calibration's
  value is confirming that rather than improving it.

`k_i = 0` is a real result: with dynamic inversion the rate loop holds attitude against the
0.30° nozzle misalignment without integral trim.

### Guidance law

```
t_go = 2h / |vz|
a_z  = |vz|/t_go + g
a_x  = −vx / t_go
```

For a terminal *velocity* constraint with free final position, `a = −v/t_go` is the
minimum-effort solution, so the gain of 1 is correct rather than tunable. The law also
credits the drag already decelerating the vehicle, which stops it over-tilting.

### Throttle planning

A receding-horizon planner replanning at 10 Hz. One scalar `p ∈ [0, 4]` fills four clamp
segments **backwards from burnout**, so low `p` means "coast, then slam" — the right shape
for a fuel-optimal burn, and monotone in `p`, which is what makes a 1-D root find valid.

The root find is a safeguarded false-position (Illinois) solve with a warm start from the
previous replan: **7.2 trajectory projections per replan** instead of a fixed 28. The
planner's projection and the plant call **one shared guidance function**, so a plan can never
be computed for a tilt law different from the one actually flown.

### Ignition

Ignition is triggered on **predicted altitude**, not on a clock time: the igniter fires when
the altitude one mean-delay ahead reaches the target. The altitude pad then only has to cover
the delay *spread* (±0.1 s) instead of the worst case (0.3 s). Worth **+3.0 points**, with
the gain concentrated exactly where it is needed — 85 %→91 % at |Vz| = 50 m/s, 56 %→65 % at
56 m/s.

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
| `tools/embedded_cost.py` | RP2350 cost model with measured solver iteration counts |
| `tools/make_figures.py` | Regenerates `figures/` from live runs |
| `LandingRocketPIDoptim_MonteCarlo.py` | Standalone coarse-to-fine PID grid-search study |

## Running it

```bash
pip install -r requirements.txt

python3 tools/smoke_test.py        # ~40 s  · model invariants must all pass
python3 lander_v2.py --quick       # ~1 min · staged comparison, small sample
python3 lander_v2.py --runs 60     # ~3 min · full 3240-scenario comparison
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
| planner at 10 Hz, optimised | 0.77 ms per replan | **0.8 %** |
| attitude loop at 200 Hz | 1.8 µs per tick | **0.05 %** |

A fixed 25-iteration bisection in the angle form would instead cost 19 ms per replan
(**19 % duty**, in a burst every 100 ms). Three changes account for the difference: the
Illinois warm start (4× fewer projections), carrying the thrust direction as a normalised
vector instead of an angle (removes `atan2` and both `sin`/`cos` from the inner loop, 2.9×
cheaper per step), and RK2 at a coarser step. Full budget and a 12-point port checklist in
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
- **Coupled 2-D drag** in the descent predictor; a decoupled 1-D law over-predicts horizontal
  velocity at ignition by up to 9 %.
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
guidance runs on the noisy nav solution. Stripped of both, the final configuration still
achieves **82.1 %** (design) and **55.4 %** (full).

---

## Known limitations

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
