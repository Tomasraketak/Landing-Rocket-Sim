# Landing-Rocket-Sim

Monte Carlo simulation and control-algorithm development for a **thrust-vector-controlled
model rocket that lands propulsively** — a hoverslam / "suicide burn".

Author: Tomas Michal · Project: Space Carrots RL Lander Physics Suite

---

## The vehicle and the problem

Two motors. The **launch** motor sits at the fin end and is spent before this scenario
begins. The **landing** motor lives under the nose cone: it points up during ascent and
down during descent, because the fins make the airframe fall **nose-first**.

So throughout the landing burn the nose is the leading end pointing at the pad, the landing
nozzle exhausts downward out of it, and the fins trail above. Two consequences drive
everything else:

- the gimbal ends up **below the CG**, so it behaves exactly like a tail-mounted motor;
- the CP is **aft of the CG**, so the airframe is statically stable nose-down and
  weathercocks into the relative wind — which is the disturbance the TVC must fight.

The scenario starts at **85 m altitude, already falling** at 35–59 m/s with 0–15 m/s of
horizontal velocity. One motor (~287 N·s, 230 N peak, 1.7 s), one shot: light it at the
right altitude, throttle it, and gimbal it so the vehicle touches down at

| gate | limit |
|---|---|
| vertical velocity | \|vz\| < 3 m/s |
| horizontal velocity | \|vx\| < 0.75 m/s |
| attitude | \|θ\| < 10° |
| *added* — angular rate | \|ω\| < 60 °/s |
| *added* — actually on the ground | h < 0.25 m |

The last two are additions: the original scored a landing without ever checking that the
vehicle reached the ground or that it was not tumbling.

The guidance is destined for real-time execution on an **RP2350** (Pico 2 W), with sensor
fusion (baro + gyro + UWB + GPS + accel + LiDAR) on a second RP2350.

---

## Headline results

**Two findings, and the second is the more important one.**

### The controller can be much better, cheaply

| configuration | design dispersions | full dispersions |
|---|---|---|
| original control law | 72.13 % | 8.21 % |
| **+ derivative from the gyro** (3 lines) | 85.99 % | 71.36 % |
| **+ cascaded attitude/rate loop** | **86.48 %** | **81.27 %** |

The first change is nearly free and is the largest single win: the original computes its
derivative term as `(theta_err - prev_err)/dt`, which differentiates a *noisy attitude
estimate*. Under real sensor noise that saturates the servo and the vehicle tumbles
(95th-percentile attitude error 49°). Taking the derivative from the gyro — the rate you
already measure — fixes it. The cascade then cuts p95 |vx| from 0.812 to **0.271 m/s** and
p95 |θ| from 14.29° to **4.52°**.

### But the envelope is impulse-limited, and no controller can fix that

Modelling the solid motor's thrust-diverting clamp correctly (clamped momentum is *wasted*,
and clamping cannot extend the ~1.7 s burn) exposes a hard feasibility limit:

| entry vz₀ | strict success | p95 \|vz\| |
|---|---|---|
| −35 … −44 m/s | **100.0 %** | ~2.1 m/s |
| −47 m/s | 99.3 % | 2.21 m/s |
| −50 m/s | 90.0 % | 4.13 m/s |
| −53 m/s | 76.0 % | 6.24 m/s |
| −59 m/s | **42.7 %** | 11.03 m/s |

Entry *horizontal* speed barely matters (83–88 % across 0–15 m/s). Usable Δv is 77.3 m/s
against 62.3 m/s of speed at the burn altitude for vz₀ = −59 — and that margin is eaten by
clamp waste (you must ignite high enough for a weak motor, then throw impulse away) plus
cosine losses from tilting. **Cap the entry envelope at roughly |vz| ≤ 47–50 m/s**, or reduce
entry speed, or fit a larger landing motor. Within that envelope the improved controller
lands ~100 % of the time.

Full numbers, confidence intervals and the four ideas that **measured worse** and were
rejected: **[RESULTS.md](RESULTS.md)**.

---

## Repository layout

| path | what it is |
|---|---|
| `LandingRocketPIDoptim_MonteCarlo.py` | The original simulation, unmodified. |
| `lander_v2.py` | Corrected plant + the staged algorithm comparison. |
| `RESULTS.md` | Measured results, both dispersion profiles, rejected ideas. |
| `docs/PHYSICS_REVIEW.md` | Line-by-line physics audit, every claim backed by a number. |
| `docs/IMPROVEMENTS.md` | Each proposed improvement, why, and what it measured. |
| `docs/EMBEDDED.md` | RP2350 cycle budget and flight-port checklist. |
| `tools/verify_physics.py` | Produces every number in the physics review. |
| `tools/smoke_test.py` | Invariants of the corrected plant. Run before trusting any MC. |
| `tools/embedded_cost.py` | RP2350 cost model with measured solver iteration counts. |

## Running it

```bash
pip install -r requirements.txt

python3 tools/smoke_test.py          # ~40 s: plant invariants must all pass
python3 lander_v2.py --quick         # ~1 min: staged comparison, small sample
python3 lander_v2.py --runs 60       # ~3 min: full 3240-scenario comparison
python3 lander_v2.py --tune          # re-tune the cascade gains under common random numbers
python3 tools/verify_physics.py      # reproduce the physics review
python3 tools/embedded_cost.py       # RP2350 budget
```

Numba JIT-compiles on first use (~20 s), then caches.

The original is unchanged and still runs as it always did:

```bash
python3 LandingRocketPIDoptim_MonteCarlo.py   # coarse-to-fine PID grid search, hours
```

---

## How the algorithms work

### Throttle planning

A receding-horizon planner replanning at 10 Hz. Its parameterisation is the original's and
it is a good one: a single scalar `p ∈ [0, 4]` fills four throttle segments **backwards from
burnout**, so low `p` means "coast, then slam". That is the right shape for a fuel-optimal
suicide burn, and it is monotone in `p`, which is what makes a 1-D root find valid.

Changes here: the fixed 25-iteration bisection became a safeguarded false-position (Illinois)
solve with a warm start — 28 trajectory projections per replan down to **7.2** — and the
planner's projection and the plant now call **one shared guidance function**, so a plan can
no longer be computed for a tilt law different from the one actually flown.

### Attitude control

An outer attitude-proportional loop feeds an inner **gyro** rate loop, parameterised by
bandwidth and damping ratio:

```
k_rate = 2·ζ·ω_n
k_th   = ω_n / (2ζ)
ω_cmd     = k_th · θ_err
α_req     = k_rate · (ω_cmd − ω_gyro)
τ_req     = I·α_req − τ_aero_estimate
sin δ     = −τ_req / (T_est · L_gimbal)      ← dynamic inversion
```

Closing that loop gives `ω_n² = k_rate·k_th` and `2ζω_n = k_rate`, so the two knobs are
physically meaningful and transferable to hardware. Tuned under common random numbers:
**ω_n = 9.0 rad/s, ζ = 1.0, k_i = 0** — no integral trim is needed once dynamic inversion
removes the thrust-dependent gain.

That last point matters more than it looks. The torque a servo command produces is
`τ = −T·sin(δ)·L`, **linear in thrust**, and thrust varies from 230 N to 10 N along the curve
times a 0.1–1.0 throttle. The original's direct PID→servo mapping therefore had an effective
loop gain sweeping by up to **230×** during a single burn. Inverting the actuator removes
that entirely.

### Guidance

Unchanged in its essentials, because it was already right: `t_go = 2h/|vz|`,
`a_z = |vz|/t_go + G`, `a_x = −vx/t_go`. For a terminal *velocity* constraint with free final
position, `a = −v/t_go` is genuinely the minimum-effort solution — I tried replacing it and
had to revert. Added: crediting the drag that is already decelerating the vehicle, so the law
stops over-tilting.

---

## Physics corrections in `lander_v2.py`

Full detail and measurements in [docs/PHYSICS_REVIEW.md](docs/PHYSICS_REVIEW.md).

- **Aero normal force now appears in the force balance**, not only the moment balance. The
  omitted side force was worth ~1.3 m/s of horizontal velocity over a burn at 5° AoA —
  larger than the 0.75 m/s gate it was judged against.
- **Pitch damping scaled physically** from `C_Nα`, arm and dynamic pressure. The original's
  `0.1·|v|·I` was **~10× stronger** than slender-body aerodynamics predicts, handing the
  controller an order of magnitude of free damping.
- **One aero moment arm**, used by both plant and feedforward. They previously disagreed by
  1.71× (0.60 m hard-coded in the plant vs 0.35 m declared in the feedforward).
- **Motor indexed by burned propellant, not wall-clock time.** Total impulse is now conserved
  exactly regardless of throttle history, part throttle extends the burn, and running the
  tank dry becomes a modelled failure mode. Previously a typical landing discarded 25–43% of
  the grain and the motor quit at 1.75 s regardless.
- **Coupled 2-D drag in the descent predictor.** The decoupled 1-D law over-predicted
  horizontal velocity at ignition by up to 9%.
- **Self-consistent geometry**: 1.40 m airframe, CG mid-body, 0.70 m gimbal arm, 0.35 m CP
  arm, inertia derived from them. The original's arms lay outside the body implied by its own
  inertia formula.
- **Correlated motor dispersion.** `MOTOR_VARIANCE = 0.10` actually delivered only **2.1%**
  total-impulse spread, because 11 independent per-knot draws average out; burn time was never
  dispersed at all.
- **Common random numbers.** Every configuration flies the identical scenario list. The
  original drew fresh noise per candidate inside the grid search, giving ±5.5% sampling noise
  at 162 flights — far larger than the gap between good candidates, so its stage winners were
  substantially an RNG lottery.
- Plus: seeded and reproducible; wind, gusts, mass/Cd spread, nozzle bias and sensor errors
  added; touchdown sub-step units fixed; filters expressed as time constants rather than
  per-step coefficients.

### Honesty flag

The original let its controller read the *realised* noisy thrust curve and the exact vehicle
state — neither is available in flight. Those cheats are preserved in the ladder so that
algorithm-vs-algorithm comparisons stay clean, and removed in a separately reported `HONEST`
run. Stripped of every cheat, the final configuration still achieves **99.91%** (design
dispersions) and **71.85%** (full dispersions).

---

## Known limitations

- The success gates gate velocity and attitude, not **landing position**. ZEM/ZEV position
  control is implemented (`OPT_POSCTL`) but off by default, because enabling it costs vertical
  margin for something the criteria do not score.
- **CG travel is not modelled.** The landing propellant sits in the nose, so as it burns the
  CG moves aft and the gimbal arm grows by up to ~10%. Inertia scales with mass; the arms are
  fixed.
- **Servo backlash and transport delay** are not modelled (quantisation, rate and
  acceleration limits are).
- Within the feasible envelope the success rate saturates, so **uniform sampling can no longer
  measure anything** there. Estimating a 10⁻³ failure probability needs importance sampling
  toward the tails.
- The impulse limit above |vz₀| ≈ 47-50 m/s is a **vehicle sizing** conclusion, not a control
  one. It deserves a trade study (entry speed vs motor impulse vs clamp waste) that this
  repository does not yet contain.
- The wind is a disturbance to be rejected, not **estimated**. With UWB/GPS ground velocity
  and accelerometer specific force you could identify it directly and feed it forward.
