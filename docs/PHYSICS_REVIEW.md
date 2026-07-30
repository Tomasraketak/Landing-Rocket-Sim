# Physics review of `LandingRocketPIDoptim_MonteCarlo.py`

Every claim below is backed by a number produced by `tools/verify_physics.py`, not by
reading alone. Line numbers refer to the original file as committed.

The headline: **the equations of motion are sound and several things that are easy to get
wrong are right.** The problems are concentrated in (a) an aero model that is internally
inconsistent, (b) a mass-flow term that follows clamped rather than raw thrust, and (c) a
Monte Carlo and grid search that are statistically weaker than their flight counts suggest.

The most consequential result is not a coding error at all. Modelling the solid motor's
thrust-diverting clamp correctly reveals that **the entry envelope is impulse-limited above
about |vz| = 47-50 m/s** — no guidance algorithm can recover those cases. See §4.1.

---

## 1. What is correct

Worth stating explicitly, because these are the parts people usually get wrong:

| Item | Verdict |
|---|---|
| `t_go = 2h/\|vz\|` | Correct for constant deceleration to rest. |
| `req_a_z = \|vz\|/t_go + G` | Correct — gravity compensation belongs in the *thrust* demand. |
| `req_a_x = -vx/t_go` | **Optimal.** For a terminal velocity constraint with free final position the minimum-effort solution really is `-v/t_go`. Do not "improve" the gain (I tried; see IMPROVEMENTS.md). |
| Closed-form drag freefall, `v² = vt² − (vt² − v₀²)·e^(−2gΔh/vt²)` | Correct solution of `v dv/dh = g − v²/vt²`. |
| `t_fall = (vt/g)(atanh(u₂) − atanh(u₁))` | Correct. |
| Thrust vector rotated by the gimbal angle (L413–414) | Correct, and commonly omitted. The nozzle deflection tilts the whole thrust vector, not just the torque. |
| `v_imp = √(vx² + vz² + 2gh)` cutoff | Sound specific-energy criterion: "what would I hit at if I cut thrust now". |
| Anti-windup by conditional integration (L384–392) | Correct approach. |
| `p_to_k_array` throttle parameterisation | Genuinely good. Filling four segments backwards from burnout gives "coast then slam", the right shape for a fuel-optimal suicide burn, and it is **monotone in `p`**, which is what makes the 1-D bisection valid. |
| Bisection direction in `find_optimal_h_for_k` | Correct — converges to the lowest altitude that still arrests the descent. |
| `get_k_factor` re-gridding over remaining burn time on each replan | Standard receding-horizon behaviour. |
| Torque/PID sign consistency | Self-consistent. See §3. |

Vehicle numbers check out: total impulse of the tabulated curve is **286.83 N·s** against a
declared 288.82 (+0.69%), average thrust 163.9 N, peak 230 N — a legitimate H-class motor.
Terminal velocity 76.9 m/s, so every initial condition (35–59 m/s) is still accelerating.
Peak T/W = 7.33, and at the 0.1 throttle floor T/W = 0.73 < 1, which is *required* for a
controllable suicide burn.

---

## 2. Aero model: three inconsistencies

### 2.1 The feedforward and the plant disagree on the moment arm by 1.71×

```
plant   (L428): 0.5*RHO*v²*AREA * 0.6 * sin(α) * 2.0   =  q·A·(2 sin α) · 0.60   → arm 0.60 m
feedfwd (L368): F_N * L_CG_CP                          =  q·A·(2 sin α) · 0.35   → arm 0.35 m
```

The `0.6` in the plant is a bare literal; nothing declares it as a moment arm. Given the
two-motor layout (landing motor under the nose cone, fins trailing), `NOMINAL_DIST = 0.7`
(CG→nose gimbal) and `L_CG_CP = 0.35` (CG→CP, aft) are mutually consistent for a ~1.4 m
airframe with the CG near mid-body. **So 0.35 is the real geometry and the plant is the one
in error**, overstating the aero disturbance by 1.71×.

Measured cost at 50 m/s and 5° AoA: plant τ = 1.387 N·m, feedforward cancels 0.809 N·m,
residual 0.578 N·m.

Interesting follow-up: once a proper rate loop is in place this barely matters. Deliberately
feeding the controller the wrong arm changes the strict success rate by well under a point,
because good feedback rejects the residual anyway. Feedforward gain accuracy matters most
when the feedback is weak.

### 2.2 Pitch damping is ~10× too strong

```
L428: − DAMPING_FACTOR * omega * |v| * moi     →  damping RATE = 0.1·|v|  [1/s]
```

Slender-body crossflow damping is `τ = −½ρ|v|·A·C_Nα·d²·ω`, i.e. a rate of
`½ρ|v|A C_Nα d²/I`:

| \|v\| | physical rate | code rate | ratio |
|---|---|---|---|
| 30 m/s | 0.30 /s | 3.00 /s | 10.1× |
| 50 m/s | 0.50 /s | 5.00 /s | 10.1× |
| 70 m/s | 0.70 /s | 7.00 /s | 10.1× |

This is the single most flattering error in the file: it hands the controller an order of
magnitude of free attitude damping. Any PID tuned against it will look better in simulation
than in flight. Note the form is also dimensionally odd — multiplying by `moi` makes the
expression a *rate* dressed as a torque, so `DAMPING_FACTOR` silently carries units of s/m.

### 2.3 The normal force produces torque but no side force

`aero_torque` (L428) is built from a normal force `F_N`, but `ax`/`az` (L430–431) contain
only thrust and drag. The same `F_N` that pitches the vehicle pushes it sideways, and that
term is missing:

| \|v\| | AoA | F_N | F_N/weight | Δvx over a 1.75 s burn |
|---|---|---|---|---|
| 50 m/s | 2° | 0.93 N | 0.029 | 0.51 m/s |
| 50 m/s | 5° | 2.31 N | 0.074 | **1.26 m/s** |
| 50 m/s | 10° | 4.61 N | 0.147 | 2.52 m/s |

At a realistic 5° AoA the omitted side force integrates to ~1.3 m/s of horizontal velocity
— **larger than the 0.75 m/s gate it is being judged against.** This is the most
result-relevant gap in the force balance.

---

## 3. Geometry does not close, and the comments mislead

`moi = (1/12)·m·HEIGHT_CG²` is the thin-rod-about-**centre** formula, so it implies a total
length of 1.2 m and a body extending ±0.60 m from the CG. But `NOMINAL_DIST = 0.7` and the
plant's implied CP arm of 0.60 m put the gimbal *beyond the tip* and the CP *at* it. Either
`HEIGHT_CG` is being used as a half-length (then the inertia is wrong by ~4×) or the arms
are wrong.

On the comments: `"Distance from CG to nose motor pivot"` (L45) and
`"Tractor configuration: CP is behind CG"` (L367) are **both literally correct** for this
vehicle — the landing motor really is in the nose, and with the fins trailing the CP really
is downstream of the CG. What is confusing is that the nose motor behaves exactly like a
tail motor, because the vehicle descends nose-first: the gimbal ends up *below* the CG, which
is why `torque_thrust = -T·sin(δ)·NOMINAL_DIST` has the sign it does.

Verified: with θ measured from vertical toward +x and thrust `T·(sin(θ+δ), cos(θ+δ))`, the
generalised torque of a force applied a distance *d* along the body axis is `τ = Fx·d`. The
leading minus sign therefore encodes *d = −NOMINAL_DIST* (gimbal below the CG), and the PID
sign `raw_tvc = -(P+I+D)·…` closes the loop correctly for that. Empirically the loop tracks
with bounded error and never diverges, confirming the polarity. Control authority is ample:
14.03 N·m at 230 N (≈2094 °/s²) versus a 5° AoA aero disturbance of 0.69 N·m.

---

## 4. The motor model: mass flow should follow raw, not clamped, thrust

**Correction to an earlier version of this review.** I initially criticised the time-indexed
thrust curve on the grounds that throttling discarded propellant. That criticism was wrong,
and the original was right: the landing motor is a **solid** grain with a thrust-diverting
clamp that splits exhaust symmetrically to both sides. So

- the grain burns on its own schedule and the clamp cannot slow it down — thrust really is a
  function of **wall-clock burn time**, exactly as `get_raw_thrust` has it;
- diverted momentum is genuinely **wasted**, so delivered impulse is *not* conserved under
  throttling and partial waste is by design;
- burn duration is a **hard constraint**: the whole landing must fit inside ~1.7 s and no
  amount of clamping buys more time.

There is a real defect here, but it is the opposite of what I claimed:

```
L408:  current_mass -= actual_thrust * MASS_FLOW_RATIO * dt_phys
```

`actual_thrust` is the **post-clamp** thrust, so clamping to 0.6 slows mass loss to 60% of
the true rate. A solid grain regresses at full rate whatever the clamp is doing, so mass flow
must follow the **raw** thrust. Measured effect: at a typical 0.8 mean clamp setting the
original under-consumes ~0.07 kg, leaving the vehicle up to ~2% heavier than it should be
through the burn. Modest and conservative in direction, but systematic.

Also, and more importantly, **burn duration is never dispersed** (§5.1): the time axis is
untouched, so every simulated motor burns for exactly 1.75 s. For a solid motor this is the
dispersion most likely to bite in reality, because burn rate varies strongly with propellant
temperature. A faster-burning grain delivers the same impulse in less time — a taller,
narrower curve — and if the planner assumes 1.75 s it can plan a burn that runs out of motor
before it runs out of velocity. `lander_v2.py` models this with two independent knobs, an
impulse scale and a burn-rate scale.

### 4.1 The envelope is impulse-limited, and this was hidden

Modelling the clamp correctly exposes a hard feasibility limit that the propellant-conserving
model concealed. Ideal Δv at full thrust is 94.5 m/s; gravity loss over the burn is 17.2 m/s;
so usable Δv is **77.3 m/s** with *zero* clamp waste. Speed at a ~30 m ignition altitude is
44.8 m/s for an entry vz of −35, but **62.3 m/s** for −59.

Since the ignition altitude must be high enough that even a weak motor can arrest the
descent, a nominal motor must then clamp — and every bit of clamping is lost impulse. Add
cosine losses from tilting to null horizontal velocity and the margin at the top of the
envelope disappears. Measured, with the best controller from this study:

| entry vz | strict success | p95 \|vz\| | burnt out before touchdown |
|---|---|---|---|
| −35 … −44 m/s | 100.0 % | ~2.1 m/s | 50–67 % |
| −47 m/s | 99.3 % | 2.21 m/s | 82 % |
| −50 m/s | 90.0 % | 4.13 m/s | 87 % |
| −53 m/s | 76.0 % | 6.24 m/s | 93 % |
| −59 m/s | 42.7 % | 11.03 m/s | 99 % |

Entry *horizontal* speed barely matters (83–88 % across the whole 0–15 m/s range). This is an
**impulse deficit, not a control deficiency** — no guidance algorithm can fix it. The
practical options are to cap the entry envelope at roughly |vz| ≤ 47–50 m/s, to reduce entry
speed (lower deployment, more drag, a drogue), to fit a larger landing motor, or to reduce
clamp waste by igniting later with tighter timing.

## 5. The Monte Carlo is weaker than 5400 flights suggests

### 5.1 `MOTOR_VARIANCE = 0.10` delivers 2.1%, not 10%

`generate_noisy_curve` draws an **independent** ±10% uniform perturbation at each of 11
interior curve points. Those average out. Over 40 000 draws:

- realised total-impulse spread: mean −0.00%, **σ = 2.09%**
- 5th–95th percentile: −3.42% … +3.43%
- worst case seen: 7.38%
- **burn-time dispersion: exactly 0%** — the time axis is never perturbed

Real motor-to-motor variation is a *correlated* shift of the whole curve (total impulse and
burn duration together), not independent jitter at each knot. The intended ±10% is being
attenuated by ~√11.

### 5.2 The grid search compares candidates on different random scenarios

`run_grid_search_numba` draws a fresh ignition delay and motor curve **inside** the `prange`
loop for every `(kp, ki, kd)`. With 162 flights per candidate the sampling noise on the
success count is:

| true rate | 1σ | 95% interval |
|---|---|---|
| 85 % | 2.8 % | ±5.5 % |
| 95 % | 1.7 % | ±3.4 % |

The gap between good candidates is far smaller than that, so each stage's "winner" is
substantially an RNG lottery — and the coarse-to-fine refinement then zooms in around that
noise. The fix is **common random numbers**: pre-generate the scenario list once and fly
every candidate against the identical set. Nothing else about the search needs to change.

Related: nothing is seeded, so no reported success rate can be reproduced exactly. (The
`random.uniform` fork-correlation I suspected in `worker_task` did *not* reproduce on this
platform — 8/8 distinct draws across a forked pool.)

### 5.3 Missing dispersions

Only motor curve shape and ignition delay are dispersed. Absent: wind and gusts, dry-mass
and Cd spread, nozzle/CG misalignment, IMU noise and bias, alignment error, altimeter error,
servo quantisation and backlash. Wind and nozzle bias are the two that dominate a real model
rocket, and nozzle bias in particular is a *persistent* torque that only integral action or
a position term can remove.

### 5.4 The controller is given information it cannot have in flight

Two cheats, both consequential:

1. **Thrust dispersion compensation** (L309–312) divides by `get_raw_thrust(t_burn, curve)`
   — the *realised noisy* curve. No flight computer has a thrust sensor.
2. **The planner receives the noisy curve** (L290), so the MPC plans against the true motor.

Worse, the two fight each other. The MPC solves for `k` against the *noisy* curve, then the
executor rescales so delivered thrust follows the *nominal* curve:

```
k_planned      from the MPC, referenced to noisy(t)
expected       = NOMINAL(t) · k_planned
target_k       = expected / noisy(t)
delivered      = noisy(t) · target_k = NOMINAL(t) · k_planned     ← not what was planned
```

Measured mismatch between planned and delivered force on one noisy draw: −0.9%, −3.3%,
−4.6%, +1.3%, −0.3%, −8.5% across the burn. The 10 Hz replanning masks it, but the executed
trajectory is not the planned one.

---

## 6. Smaller defects

**Success criteria ignore final altitude.** `ok = |vz|<3 and |vx|<0.75 and |θ|<10` — `h_fin`
is returned and discarded, and `simulate_tvc_descent` breaks on `engine_on and vz >= 0`. So
a vehicle that arrests its descent in mid-air exits and is then graded. I probed this hard
(ignition altitude biased up to +35 m, motor over-powered by 25%) and **could not reach it**:
the 0.1 throttle floor plus the `v_imp < 1.75` cutoff always drag the vehicle to the ground.
It is therefore a **latent** scoring defect — wrong by construction, currently masked — not
an active inflator of the reported numbers.

**Sub-step touchdown interpolation has a units error** (L436). `fraction = h / -vz` is a
*time* in seconds, then used as `vx += ax * dt_phys * fraction`, applying the correction
1000× too small. Effect on reported impact velocity is sub-mm/s — a correctness wart, not a
result-changer.

**The target filter is dt-dependent.** `filtered_target_theta += (target − filtered) * 0.20`
is a per-*step* constant, giving τ = 4 ms (≈40 Hz cutoff) at dt = 1 ms — essentially no
filtering, and the bandwidth silently changes if dt changes. Should be `a = dt/(τ+dt)`.

**The control loop runs at 1 kHz on noise-free signals.** The D term differentiates an
unfiltered error at 1 kHz. Real firmware runs 50–500 Hz against a noisy gyro, and D gain is
exactly what noise limits. Gains tuned here are not directly transferable.

**`alpha` is reused for two different quantities** in one function — angle of attack (L361)
and angular acceleration (L432). No bug, since the first is dead by then, but it is a trap.

**Predictor/plant mismatch in `analytical_freefall`.** `vx` is propagated with a *decoupled*
1-D drag law, `vx/(1 + k·vx·t)`, when drag couples through `|v|`. Since `|vz| ≫ |vx|` the
true horizontal decay is much faster:

| vx₀ | vz₀ | vx truth | vx code | error |
|---|---|---|---|---|
| 6 | −35 | 5.427 | 5.913 | +9.0 % |
| 15 | −35 | 13.498 | 14.466 | +7.2 % |
| 15 | −59 | 13.543 | 14.641 | +8.1 % |

The `vz` error stays under 0.2 m/s, so this is mostly a horizontal-channel bias: the planner
believes more horizontal velocity remains at ignition than actually does.

**Ignition margin is computed at the wrong velocity.** `v_avg = vz - 9.81*0.15` uses the
velocity at 85 m, not at the ignition altitude, which is substantially higher by then. The
margin is therefore ~12% short. Note the *worst-case* delay is the right choice here and
should be kept — see IMPROVEMENTS.md §"What I got wrong".

**Performance.** `simulate_tvc_descent` allocates `np.zeros((15000, 17))` = 2.04 MB on every
call including grid-search flights that never record telemetry, and the buffer is 50×
oversized (max 300 rows are written). `fast_euler_projection` never exits on ground contact
— it integrates to −1000 m or t = 15 s, so a failed probe runs the full 750 steps, 25+ times
per replan, 10 times a second.

---

## Reproducing

```bash
python3 tools/verify_physics.py     # every number in this document
python3 tools/smoke_test.py         # invariants of the corrected v2 plant
```
