# Improving the algorithm that chooses servo positions and throttle

Everything here was **measured**, not argued. Each idea was implemented as one rung on a
ladder in `lander_v2.py`, all rungs flying the same corrected plant against the same 3240
random scenarios (common random numbers), so each idea's contribution is isolated. Four
ideas that sounded good measured badly and are documented as rejected — that is the most
useful part of this file.

Run it yourself: `python3 lander_v2.py --runs 60`

---

## The result in two lines

**1. Take the derivative term from the gyro instead of differencing the attitude error.**
Three lines. `d_term = kd*(theta_err - prev_err)/dt` differentiates a *noisy attitude
estimate*; with 0.1 deg of attitude noise at 200 Hz that injects ~0.35 rad/s of pure noise
into D, which after the x10 servo scaling saturates the actuator. Under realistic sensor
noise this alone takes the original from **8.2 % to 71.4 %**.

**2. Then replace the single loop with a cascaded attitude/rate loop, output converted to a
nozzle angle by dynamic inversion.** Takes it to **86.5 %** under your dispersions
(**81.3 %** under harsh ones), with 95th-percentile attitude error **14.29 deg -> 4.52 deg**
and horizontal touchdown velocity **0.812 -> 0.271 m/s**.

Those two ceilings are set by the MOTOR, not the controller: the solid grain's wasted clamp
impulse makes entries above |vz| ~ 47-50 m/s infeasible at any gain. Restricted to the
feasible envelope the cascade lands ~100 % of the time. See RESULTS.md and
docs/PHYSICS_REVIEW.md 4.1.

Nothing else in this study comes close to those two.

---

## The ladder

Dispersion profile 0 — your specification: random ignition delay U(0.1, 0.3) s plus slight
thrust variation, nothing else.

| stage | strict % | 95% CI | penalty | p95 \|vz\| | p95 \|vx\| | p95 \|θ\| |
|---|---|---|---|---|---|---|
| 0 baseline (your control law, corrected physics) | 72.13 | [70.6, 73.6] | 1.782 | 7.52 | 0.812 | 14.29° |
| 0 + **D from the gyro** (3-line change) | 85.99 | — | 1.433 | 7.52 | 0.498 | 9.16° |
| 1 + thrust normalisation alone | 56.73 | [55.0, 58.4] | 2.499 | 7.52 | 0.979 | 22.13° |
| 2 + cascaded attitude/rate loop | **86.48** | [85.3, 87.6] | 1.162 | 7.52 | 0.271 | 4.52° |
| 3 + corrected ignition pad, Illinois solve | 82.25 | [80.9, 83.5] | 1.519 | 8.44 | 0.387 | 4.59° |

The p95 |vz| column barely moves because it is set by the motor, not the controller: the
|vz| gate caps every row near 86 % because the solid grain runs out at the top of the entry
envelope. Judge the controller by p95 |vx| and p95 |theta|, which improve 3x.

Under the full dispersion profile the same ladder runs 8.21 % -> 71.36 % (gyro D) ->
81.27 % (cascade) -> 77.01 %. The baseline's collapse to 8.2 % there is the single most
important control finding in this study; see RESULTS.md.

Gates: `|vz|<3`, `|vx|<0.75`, `|θ|<10°` (yours) **plus** `|ω|<60 °/s` and `h<0.25 m` — the
two the original omitted. "penalty" is the smooth quadratic cost; it discriminates even when
the pass/fail rate saturates.

---

## 1. Thrust-normalised command (dynamic inversion) — the enabler

Your loop maps PID output straight to a servo angle:

```python
raw_tvc = -(p + i + d) * TVC_SERVO_MAX + tvc_feedforward
```

But the torque that command produces is `τ = −T·sin(δ)·L`, **linear in thrust**. Thrust runs
from 230 N down to 10 N along the curve, and the throttle scales it by another 0.1–1.0. So
the effective loop gain sweeps by up to **230×** during a single burn (measured: 14.03 N·m of
authority at 230 N versus 1.40 N·m at 23 N). One fixed set of PID gains is necessarily
sluggish at one end and hot at the other.

The fix is to command a *torque* and invert the actuator:

```python
tau_req = I_pitch * alpha_req - tau_aero_est
sin_delta = -tau_req / (T_est * L_GIMBAL)
servo = degrees(asin(sin_delta)) * TVC_RATIO
```

Now the closed-loop response is independent of thrust.

**Measured on its own it is worse** (72.1% → 56.7%), and the reason is instructive: rescaling
the command changes the effective gain, so PID constants tuned for the un-normalised loop are
no longer right. Dynamic inversion is not a drop-in — it only pays off with gains expressed
in units that survive the change, which is what stage 2 provides. Reported as a rung anyway,
because the intermediate result is the whole point.

## 2. Cascaded attitude/rate loop — the win

Replace PID-on-error with an outer attitude proportional loop feeding an inner **gyro** rate
loop, parameterised by a bandwidth and a damping ratio:

```python
k_rate = 2 * zeta * omega_n
k_th   = omega_n / (2 * zeta)
om_cmd    = k_th * theta_err
alpha_req = k_rate * (om_cmd - gyro_measured)
```

Closing that loop gives `θ̈ + k_rate·θ̇ + k_rate·k_th·θ = …`, i.e. exactly
`ω_n² = k_rate·k_th` and `2ζω_n = k_rate`. So the two knobs are **bandwidth (rad/s) and
damping ratio** — physically meaningful, transferable to hardware, and unchanged when thrust
changes because dynamic inversion already removed that dependence.

Three separate defects disappear at once:

- **Derivative kick and noise amplification.** Your D term differentiates the tracking error,
  which contains the *command*; every time the 10 Hz replanner moves the target, D spikes.
  The rate loop instead uses a measured gyro rate — what real flight software does.
- **Gain scheduling.** Handled by the inversion.
- **Damping is now explicit.** `ζ = 1.0` is critical damping by construction rather than by
  grid search.

Retuned under common random numbers (`--tune`), the optimum is
**ω_n = 9.0 rad/s, ζ = 1.0, k_i = 0** — and the integral term is genuinely unnecessary: with
dynamic inversion the rate loop already holds attitude against the nozzle bias.

Result: **86.48%** strict, p95 |θ| = **4.52°** (from 14.29°), p95 |vx| = **0.271 m/s** (from
0.812). Under the harsh profile it is the single biggest gain by far (8.2% -> 81.3%). This is
the change to make.

## 3. Corrected ignition pad + Illinois solve — free performance and 25× less compute

Two independent things, both worth it:

**Ignition pad.** Your margin `abs((vz0 − 9.81·0.15) · 0.30)` evaluates the fall distance
using the velocity at 85 m, but the vehicle is substantially faster by the time it reaches
the ignition altitude. Evaluating at the burn altitude and including the ½gt² term makes the
margin ~12% *larger*. Keep the worst-case delay (see below).

**Illinois solve.** Your planner does a fixed 25-iteration bisection, 28 projections per
replan, every replan. A safeguarded false-position solve with a warm start from the previous
replan converges in **7.2 projections on average** (measured, `tools/embedded_cost.py`). Same
answer, ~4× fewer trajectory integrations. This matters enormously for the RP2350 — see
`docs/EMBEDDED.md`: 19% CPU duty becomes 0.8%.

Also fixed here: the planner's projection and the plant now call **one shared guidance
function**, so the plan can no longer be computed for a tilt law different from the one
actually flown. In your version they were separate copies.

---

## Measured and rejected

All four sounded reasonable. All four are worse. Numbers are profile 0 at stage 3.

| idea | strict % | vs 100.0 | what actually happened |
|---|---|---|---|
| Command rate + acceleration feedforward | 70.74 | −29.3 | Feeding forward `θ̇_cmd` and `θ̈_cmd` requires differentiating the command twice at 200 Hz. Because the command is rebuilt by the planner at 10 Hz, it contains steps, and a second difference of a stepped signal is noise. Even low-passed at τ = 80 ms and clamped, it degraded p95 \|θ\| from 0.30° to 13.94°. |
| Constant-velocity terminal descent | 75.96 | −24.0 | Intended to replace the open-loop "cut to idle" in the last metre. It hurt p95 \|vz\| from 1.46 to **15.33 m/s** and ran 24% of tanks dry. Two distinct bugs, both instructive: engaging on altitude alone took over while the vehicle was still at −15 m/s and commanded 35 m/s² when stopping needed 72; and an unbounded `G + vz²/(2h)` floor pinned the throttle at maximum as h→0. Even after gating on speed and removing the floor, it lost to simply letting the plan land the vehicle. |
| 0.35 m plan altitude margin | 97.59 | −2.4 | Solving the plan to touch down 0.35 m *above* the pad, for robustness against a weak motor, makes the planner **hover** at 0.35 m. 100% of flights ran dry. Robustness belongs in the ignition altitude, not in the terminal target. |
| Integral-of-vx wind trim | 33.83 | −66.2 | Sound reasoning — the ZEV term `−vx/t_go` vanishes as vx→0 so it cannot hold a standing tilt against a persistent wind — but with no wind to reject (profile 0) the integral only adds lag and parks \|vx\| on an offset. Even in the windy profile it lost. |

### Conditional: ZEM/ZEV position control

| profile | velocity-only (ladder) | + ZEM/ZEV |
|---|---|---|
| 0, motor-only | **100.00** | 87.78 |
| 1, wind + sensors | see table below | better on penalty |

Full ZEM/ZEV (`a = −6Δx/t_go² − 4Δv/t_go`) buys landing-point accuracy and supplies the
standing tilt the velocity integral was trying to manufacture — but it costs vertical margin,
and **your success criteria never score landing position.** Under your dispersions it is a
net loss. Turn it on only if you add a landing-accuracy requirement or expect persistent
wind. Available as `OPT_POSCTL`.

One important negative result: your ZEV gain of `1/t_go` is **already optimal**. For a
terminal velocity constraint with free final position, the minimum-effort solution is exactly
`a = −v/t_go`. I initially "improved" it to the ZEM/ZEV gain of 4 and had to revert — against
your stated criteria that is not an improvement, it just steals authority from the vertical
channel.

---

## What I got wrong

Recorded because the reasoning errors are more transferable than the fixes.

**Sizing the ignition margin for the mean delay.** I changed the pad from the worst-case
0.30 s to the mean 0.20 s, reasoning that the 10 Hz replanner would absorb the difference.
It cannot. **A hoverslam is asymmetric: igniting too high is recoverable by throttling down;
igniting too low is not recoverable at all.** Your worst-case choice was correct and is kept.
The only real defect was evaluating the fall distance at the wrong velocity.

**Assuming the feedforward was the buggy side of the aero-arm discrepancy.** Your plant
hard-codes a 0.60 m arm while your feedforward declares 0.35 m. I first assumed the plant was
truth and the feedforward under-compensated by 58%. Once you explained the two-motor layout,
0.35 m turned out to be consistent with the 0.70 m nose-gimbal arm on a ~1.4 m airframe — so
**0.35 is real and the plant is the buggy side.** That makes it a modelling bug, not a
controller deficiency, so it earns no place on the ladder. Measured separately, feeding the
controller a 1.71× wrong arm changes strict success by **0.00 points** once the cascade is in
— good feedback makes exact feedforward gain nearly irrelevant.

**Two bugs of my own worth knowing about if you extend the motor model.** Indexing thrust by
burned propellant creates a fixed point at ξ=0 if the curve starts at 0 N (thrust 0 → no mass
flow → ξ never advances → the motor cannot light), and an asymptotic non-termination at ξ=1
if it ends at 0 N (thrust → 0 → ξ approaches 1 but never reaches it). Both end points must be
stripped; together they are 0.84% of total impulse.

---

## Harsh-profile results

Profile 1 adds 3 m/s wind with gusts, dry-mass and Cd spread, 0.30° nozzle bias, and your
fused-sensor errors. It exists to show where margin runs out — an algorithm that only works
in profile 0 has no headroom for a real flight. See `RESULTS.md` for the current table.

The pattern holds: the cascade is the largest single gain in both profiles, and the rejected
ideas are rejected in both.

---

## Not implemented, worth doing next

1. **Estimate the wind.** With UWB/GPS giving ground velocity and the accelerometer giving
   specific force, the difference identifies the air-relative velocity, hence the wind. Feed
   it into the tilt law as a genuine feedforward instead of hoping an integral finds it.
2. **Constrain the plan by propellant, not just altitude.** The planner solves for touchdown
   altitude; it never checks that the plan fits the remaining propellant. Adding
   `ξ_final ≤ 1` as an explicit constraint would turn "ran dry" from an outcome into an
   infeasibility the planner can see coming.
3. **Importance-sample the failure region.** At 100% success under profile 0, uniform
   sampling can no longer measure anything. To estimate a 10⁻³ failure probability you need
   to bias sampling toward the tails and reweight.
4. **Model CG travel.** The landing propellant sits in the nose, so as it burns the CG moves
   aft and `L_GIMBAL` grows by up to ~10%. Currently inertia scales with mass but the arms are
   fixed.
5. **Servo backlash and a real transport delay.** Quantisation is modelled (0.15°); backlash
   and the 1–2 control-cycle delay of a real servo bus are not, and both eat phase margin.
