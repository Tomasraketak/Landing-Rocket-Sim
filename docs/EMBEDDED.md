# Running the guidance on an RP2350

Target: **RP2350** (Raspberry Pi Pico 2 W) — dual Cortex-M33 @ 150 MHz with a
**single-precision** FPU (FPv5-SP) and DSP extensions, 520 KB SRAM. A second RP2350 handles
sensor fusion (baro + gyro + UWB + GPS + accel + LiDAR).

The single most important consequence: **there is no double-precision hardware.** `double`
arithmetic is software-emulated and roughly 10–50× slower than `float`. The flight port must
be `float32` end to end. (The simulation uses float64 deliberately, so that numerical error
in the *reference* never masks an algorithmic problem — but that is a simulation choice, not
a flight one.)

Numbers below come from `python3 tools/embedded_cost.py`, which combines a published-timing
op-count model for one projection step with **measured** solver iteration counts taken by
re-running the real solver logic against the compiled projection.

---

## Cost of one trajectory-projection step

The planner's inner loop. Cycle costs assume FPv5-SP single precision and newlib
transcendentals.

| block | cycles | share |
|---|---|---|
| `guidance_tilt` (incl. one `atan2f`) | 316 | 37.0 % |
| `sin`/`cos` of the thrust angle | 240 | 28.1 % |
| `thrust_ref` (linear scan + interpolate) | 46 | 5.4 % |
| drag magnitude and components | 50 | 5.9 % |
| `k_from_plan` segment lookup | 29 | 3.4 % |
| mass / ξ update | 26 | 3.0 % |
| state integration | 18 | 2.1 % |
| terminal gate + throttle slew | 18 | 2.1 % |
| **total per step** | **~854** | = 5.7 µs |

**65% of the step is transcendental functions**, and all of it is avoidable. The guidance only
needs a *direction*, not an angle: carry the normalised acceleration vector `(ax, az)/|a|` and
`sin θ = ax/|a|`, `cos θ = az/|a|` fall out directly, removing the `atan2f` **and** both
`sinf`/`cosf`. That alone makes the step **2.9× cheaper** (854 → 298 cycles).

## Replan budget at 10 Hz

Measured projections per replan: **28 always** for the original's fixed 25-iteration
bisection, versus **6.8 cold / 7.2 warm** for the safeguarded false-position (Illinois) solve.

| solver | projections | cycles | ms | CPU duty |
|---|---|---|---|---|
| original: 25× bisection, angle form | 28.0 | 2 851 010 | 19.01 | **19.0 %** |
| Illinois cold start, angle form | 6.8 | 692 388 | 4.62 | 4.6 % |
| Illinois warm start, angle form | 7.2 | 733 117 | 4.89 | 4.9 % |
| Illinois warm start, **vector form** | 7.2 | 230 243 | 1.53 | 1.5 % |
| + dt 0.02 → 0.04 with RK2 | 7.2 | 115 122 | **0.77** | **0.8 %** |

So the original's planner is feasible but expensive — 19% of one core, in a 19 ms burst every
100 ms, which is a lot of jitter to hide from a servo loop. The optimised form is 0.8% in a
0.77 ms burst.

## Attitude loop at 200 Hz

| version | cycles | duty at 200 Hz |
|---|---|---|
| cascade + dynamic inversion + aero FF | 815 | 0.11 % |
| with `asin(x) ≈ x + x³/6`, vector guidance | 365 | 0.05 % |

Negligible either way. Note the nozzle deflection never exceeds 5°, where
`asin(x) = x + x³/6` is accurate to better than 1e-5 rad — the library call is pure waste.

## The one-shot ignition solve

`find_ignition` runs 34 bisection iterations, each integrating a full freefall (1250 steps at
dt = 0.002) plus one projection: **6.9 Mcycles ≈ 46 ms**.

That must **not** run inside the descent control loop. Two options:

- **(a)** run it once at scenario entry, ~1.5 s before the burn. There is time.
- **(b)** better: precompute `h_ign(vx₀, vz₀)` offline as a 2-D table in flash and bilinearly
  interpolate — a few hundred cycles instead of 46 ms. A 9 × 13 float32 table is **468 bytes**
  against 520 KB of SRAM.

Option (b) also removes the only unbounded-latency operation from the flight path, which is
worth more than the cycles.

---

## Combined budget

| | duty |
|---|---|
| optimised planner at 10 Hz | 0.8 % |
| attitude loop at 200 Hz | 0.05 % |
| **total** | **~0.9 % of one core** |

There is enormous headroom. The RP2350 is not remotely the constraint — which means the
sensible use of the second core is isolation, not throughput.

---

## Flight-port checklist

1. **`float32` everywhere.** `double` on M33 is software-emulated (10–50×). Watch for
   double-promoting literals and `math.h` functions: use `sinf`/`cosf`/`sqrtf`/`atan2f`, not
   the double variants.
2. **Carry thrust direction as a normalised vector, not an angle.** Removes `atan2` + `sin`
   + `cos` from the projection inner loop — 2.9× faster per step, and it is also better
   numerically near the tilt limits.
3. **`asin(x) → x + x³/6`** for the nozzle command (|δ| ≤ 5°).
4. **Illinois warm start** instead of 25 fixed bisections — ~4× fewer projections for the
   same answer.
5. **Amortise the solve.** Run *one* solver iteration per 200 Hz tick instead of a whole
   solve every 100 ms. Same convergence (the solution moves slowly between replans), no
   multi-millisecond spike, far better jitter. This is the change that most improves
   worst-case timing.
6. **Precompute the ignition-altitude table offline.** Never solve it in flight.
7. **Core split: guidance on core 1, attitude loop + servo output on core 0.** A planner
   overrun must never be able to delay a servo update. Pass the plan across with a
   double-buffered struct and a sequence counter — no locks in the 200 Hz path.
8. **Static allocation only.** No `malloc` in the flight path.
9. **`thrust_ref` does a linear scan of 11 points.** A fixed-stride table indexed by ξ makes
   it O(1) and branch-free.
10. **Keep the attitude loop at 200 Hz, not 1 kHz.** The original ran its PID at 1 kHz
    differentiating a noise-free error signal, which is not reproducible against a real gyro.
    200 Hz with gyro-derived rate is both cheaper and more faithful — see `RESULTS.md` for
    what happens to the derivative-on-error form under real sensor noise (14.5% success).
11. **Watch the FPU context-switch cost** if you run an RTOS: lazy FPU stacking on M33 adds
    latency to the first FP instruction after a context switch. Pin the control loop to one
    core and avoid switching inside it.
12. **Validate in fixed point only if you must.** You have an FPU and 99% headroom; fixed
    point would add risk for no benefit here.

---

## What is *not* addressed by cycle counting

The projection integrates with Euler at dt = 0.02 (and the suggested RK2 at dt = 0.04). That
is a **model-fidelity** choice, not just a speed one: coarser steps bias the predicted
touchdown. Before adopting dt = 0.04, re-run `lander_v2.py` with the planner step changed and
confirm the strict success rate holds — the Monte Carlo is the arbiter, not the cycle count.
