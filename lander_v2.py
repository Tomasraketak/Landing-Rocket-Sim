# Author: Tomas Michal
# Project: Space Carrots RL Lander Physics Suite
# Description: v2 plant with a corrected force/moment balance, a propellant-budget
#              consistent motor, a full dispersion set, and a staged A/B comparison of
#              six successively better TVC / guidance / planner algorithms.
#
# The point of this file is attribution: every stage adds exactly ONE idea on top of the
# previous one, and all stages fly the SAME plant against the SAME random scenarios
# (common random numbers), so the table at the end measures each idea in isolation.
#
# Run:  python3 lander_v2.py            (full A/B, ~1-2 min after JIT warm-up)
#       python3 lander_v2.py --quick    (smaller sample, for a fast check)
#       python3 lander_v2.py --tune     (also re-tunes the stage-3+ gains under CRN)

import argparse
import math
import os
import time

import numpy as np
from numba import njit, prange

# ======================================================================
# --- VEHICLE / ENVIRONMENT CONSTANTS -------------------------------------
#
# TWO-MOTOR AIRFRAME. The launch motor sits at the fin end and is spent by the time this
# scenario starts. The LANDING motor lives under the nose cone: it points up during
# ascent and down during descent, because the fins make the vehicle fall NOSE-FIRST.
#
# So throughout the landing burn:
#   * the nose is the LEADING end, pointing at the pad, and the landing nozzle exhausts
#     downwards out of it -> the gimbal is BELOW the CG, exactly like a tail motor,
#     which is why torque_thrust = -T*sin(delta)*L_GIMBAL is the correct sign;
#   * the fins are TRAILING (up), so the CP is aft of the CG -> the airframe is
#     statically STABLE nose-down and weathercocks into the relative wind. That is the
#     disturbance the TVC feedforward exists to cancel.
#
# Geometry below uses the original file's own declared arms, which are mutually
# consistent for this layout: 0.70 m from the CG forward to the nose gimbal and 0.35 m
# from the CG aft to the CP imply a ~1.4 m airframe with the CG near mid-body.
# ======================================================================
G = 9.81
RHO = 1.225

L_BODY = 1.40            # total airframe length [m]
L_GIMBAL = 0.70          # CG -> nose gimbal pivot (leading end during descent) [m]
L_CP = 0.35              # CG -> centre of pressure, aft toward the fins [m]
_CG_OFFSET = 0.0         # CG sits at the geometric centre -> I = m*L^2/12
DIAMETER = 0.105
AREA = math.pi * (DIAMETER / 2.0) ** 2

# AXIAL (roll) inertia. A solid cylinder gives m*R^2/2, a thin shell m*R^2; a real
# airframe is between. The smaller value is taken deliberately: the gyroscopic coupling
# below scales with (I_transverse - I_axial), so under-estimating I_axial over-states
# the coupling, which is the conservative direction.
I_AXIAL_COEF = 0.5 * (DIAMETER / 2.0) ** 2      # I_axial = mass * this

CD_AXIAL = 1.0           # axial force coefficient at zero angle of attack
C_N_ALPHA = 2.0          # slender-body normal force slope, C_N = C_N_ALPHA * sin(alpha)

M_PROP = 0.330
M_INITIAL = 3.2
M_DRY = M_INITIAL - M_PROP

# Guidance entry altitude. Overridable from the environment because the measured
# igniter delay made "what entry altitude does this motor need?" a question the
# model has to answer rather than assume -- see tools/entry_envelope.py.
H_START = float(os.environ.get('LANDER_H_START', '85.0'))

# Actuator
TVC_SERVO_MAX = 10.0     # servo command limit [deg]
TVC_RATIO = 2.0          # servo deg per nozzle deg
TVC_MAX_SPEED = 500.0    # deg/s (servo shaft)
TVC_MAX_ACCEL = 2000.0   # deg/s^2
SERVO_QUANT = 0.15       # servo command quantisation [deg]

# Throttle actuator
THROTTLE_SPEED = 12.84
THROTTLE_ACCEL = 257.0
K_MIN = 0.10
K_MAX = 1.00

# Rates
DT_PHYS = 0.0005         # plant integration step [s]
CTRL_DIV = 10            # controller runs every CTRL_DIV plant steps -> 200 Hz
PLAN_DIV = 200           # planner runs every PLAN_DIV plant steps   -> 10 Hz

# Reference thrust used to normalise the stage-1 command rescale. Roughly the
# measured plateau, so the stage-1 rescale is order unity through the useful part
# of the burn. Only stages 0-1 read it.
T_REF = 100.0

# The original declared L_CG_CP = 0.35 in its feedforward but hard-coded an 0.60 m arm in
# the plant's torque line, so the two disagreed by 1.71x. Taking 0.35 as the real geometry
# (it matches the 0.70 m nose-gimbal arm on a 1.4 m airframe), the PLANT was in error --
# which makes it a modelling bug, not a controller deficiency. Fixing the plant removes it
# outright, so it earns no place on the improvement ladder. Its cost is measured instead by
# the --sensitivity run, which feeds the controller a deliberately wrong arm.
ARM_DISCREPANCY = 0.60 / 0.35

# --- dispersion sigmas (1 sigma unless stated) ---
SIG_ISP = 0.030          # specific impulse / total impulse scale
SIG_FLEVEL = 0.050       # thrust level scale (burn duration scales as s_I / s_F)
SIG_MDRY = 0.015         # dry mass
SIG_CD = 0.080           # axial drag coefficient
SIG_NOZ_BIAS = 0.30      # static nozzle/CG misalignment [deg of nozzle]
SIG_WIND = 3.00          # steady wind [m/s]
SIG_GUST = 1.20          # gust intensity [m/s]
TAU_GUST = 0.60          # gust correlation time [s]

# ROLL (the vehicle's "yaw" about its own long axis).
#
# There is no roll actuator yet -- fin control is future work -- so the airframe simply
# rotates, at whatever rate it inherited from the ascent and separation. This models it
# as a per-flight rate drawn uniformly over the stated range, in either direction, with a
# random initial phase.
#
# Nothing in this model produces a roll torque: the gimbal moment is (-L*b) x F and the
# aero moment is L_CP*(b x F_normal), and both are perpendicular to b by construction.
# So the rate is CONSTANT through the whole burn, which is the conservative reading --
# a real uncanted airframe has some skin-friction roll damping that would bleed it off.
ROLL_RATE_MAX = 90.0     # deg/s, magnitude; U(0, ROLL_RATE_MAX) with a random sign
# Sensor errors reflect the actual flight avionics: a fused baro + gyro + UWB + GPS +
# accel + LiDAR solution running on a separate RP2350. The important consequence is that
# ABSOLUTE ATTITUDE IS BOUNDED, not free-running: the estimate stays within ~1.5 deg of
# truth, so it is modelled as a bounded per-flight offset plus white noise rather than as
# an integrated gyro that drifts without limit.
SIG_ATT_ERR = 0.50       # deg, 1 sigma -> ~1.5 deg at 3 sigma, per flight
SIG_ATT_NOISE = 0.10     # deg per sample on the fused attitude
SIG_GYRO_BIAS = 0.10     # deg/s residual rate bias after fusion
SIG_GYRO_NOISE = 0.20    # deg/s per sample
SIG_ALIGN = 0.25         # initial attitude alignment error [deg]
SIG_H_BIAS = 0.20        # altimeter bias [m]
SIG_H_NOISE = 0.10       # altimeter noise [m]
SIG_V_NOISE = 0.10       # velocity estimate noise [m/s]
SIG_ACC_NOISE = 0.10     # accelerometer noise [m/s^2]
# IGNITER DELAY, MEASURED. Command to thrust ONSET. The static fire timed 1.450 s
# from command to the 5 % crossing and the operator reports 1.300-1.850 s across
# firings; the curve above puts onset 50 ms before the 5 % crossing, so onset is
# 1.250-1.800 s.
#
# This is the single most consequential number the static fire produced. At 40 m/s
# the vehicle falls 66 m during the nominal delay and arrives 14 m/s faster, and
# the 0.55 s SPREAD alone is 30 m of altitude uncertainty at light-up. The
# placeholder value was 0.10-0.30 s, and essentially every altitude margin in this
# model was sized against that.
# Overridable from the environment for the sensitivity study in
# tools/entry_envelope.py --study: "how much of the failure is the delay SPREAD,
# and how much is the motor?" is the first question the static fire raises, and it
# is answered by collapsing the spread rather than by argument.
IGN_DELAY_LO = float(os.environ.get('LANDER_IGN_LO', '1.25'))
IGN_DELAY_HI = float(os.environ.get('LANDER_IGN_HI', '1.80'))

# INSTANTANEOUS THRUST VARIATION, also from the stand: the delivered thrust can sit
# up to 25 % off the nominal curve at any moment. Modelled as a bounded
# Ornstein-Uhlenbeck deviation rather than white noise -- white noise at the 2 kHz
# plant rate would average away inside a single control tick and prove nothing,
# whereas a correlated wander of this size is what the planner actually has to
# re-solve against. sigma is half the bound, so the clamp bites occasionally.
SIG_THRUST_INST = 0.125   # 1 sigma of the multiplicative deviation
MAX_THRUST_INST = 0.25    # hard bound, as reported
TAU_THRUST_INST = 0.10    # correlation time [s]

# ======================================================================
# --- DISPERSION PROFILES ----------------------------------------------
# Profile 0 "motor" reproduces the ORIGINAL file's dispersion set, which is the regime the
# vehicle is actually specified against: a random ignition delay plus a slight thrust
# variation, and nothing else. Note the sigma: the original asked for +/-10 % per curve
# point, but 11 INDEPENDENT draws average out to ~2.1 % of total impulse, so 2 % here is a
# faithful reproduction of what it really flew, not a softening of it.
#
# Profile 1 "full" adds wind, gusts, mass/Cd spread, nozzle misalignment and sensor errors.
# It is deliberately punishing and exists to show where the margin runs out -- an algorithm
# that only works in profile 0 has no headroom for a real flight.
#
# Roll is in BOTH profiles, and column 16 is the peak rate rather than a sigma. It is a
# property of the ENVIRONMENT the vehicle is specified to fly in, not a sensor error or a
# manufacturing tolerance, so excluding it from the "design" profile would be describing a
# vehicle nobody is going to launch. Profile 2 exists to price it: identical to profile 1
# with the roll rate set to zero, so the cost of the rotating airframe is a subtraction
# rather than an argument.
#
# Columns: isp, thrust level, dry mass, Cd, nozzle bias, wind, gust, gyro bias,
#          gyro noise, alignment, alt bias, alt noise, vel noise, accel noise,
#          attitude error, attitude noise, ROLL RATE (deg/s, peak not sigma),
#          INSTANTANEOUS THRUST DEVIATION (1 sigma, bounded at MAX_THRUST_INST)
# ======================================================================
DISP = np.array([
    [0.010, 0.020, 0.000, 0.000, 0.00, 0.0, 0.0, 0.00, 0.00, 0.0, 0.0, 0.0, 0.0, 0.0,
     0.0, 0.0, ROLL_RATE_MAX, SIG_THRUST_INST],
    [SIG_ISP, SIG_FLEVEL, SIG_MDRY, SIG_CD, SIG_NOZ_BIAS, SIG_WIND, SIG_GUST,
     SIG_GYRO_BIAS, SIG_GYRO_NOISE, SIG_ALIGN, SIG_H_BIAS, SIG_H_NOISE,
     SIG_V_NOISE, SIG_ACC_NOISE, SIG_ATT_ERR, SIG_ATT_NOISE, ROLL_RATE_MAX,
     SIG_THRUST_INST],
    [SIG_ISP, SIG_FLEVEL, SIG_MDRY, SIG_CD, SIG_NOZ_BIAS, SIG_WIND, SIG_GUST,
     SIG_GYRO_BIAS, SIG_GYRO_NOISE, SIG_ALIGN, SIG_H_BIAS, SIG_H_NOISE,
     SIG_V_NOISE, SIG_ACC_NOISE, SIG_ATT_ERR, SIG_ATT_NOISE, 0.0,
     SIG_THRUST_INST],
    # Profiles 3 and 4 are an ABLATION PAIR, not flight cases. They are profile 1 with
    # the nozzle misalignment removed, with and without roll, and they exist to test one
    # specific claim: that a rolling airframe lands slightly BETTER because the roll
    # averages out a body-fixed nozzle bias. If that is the mechanism, the roll benefit
    # must vanish when the bias does.
    [SIG_ISP, SIG_FLEVEL, SIG_MDRY, SIG_CD, 0.0, SIG_WIND, SIG_GUST,
     SIG_GYRO_BIAS, SIG_GYRO_NOISE, SIG_ALIGN, SIG_H_BIAS, SIG_H_NOISE,
     SIG_V_NOISE, SIG_ACC_NOISE, SIG_ATT_ERR, SIG_ATT_NOISE, ROLL_RATE_MAX,
     SIG_THRUST_INST],
    [SIG_ISP, SIG_FLEVEL, SIG_MDRY, SIG_CD, 0.0, SIG_WIND, SIG_GUST,
     SIG_GYRO_BIAS, SIG_GYRO_NOISE, SIG_ALIGN, SIG_H_BIAS, SIG_H_NOISE,
     SIG_V_NOISE, SIG_ACC_NOISE, SIG_ATT_ERR, SIG_ATT_NOISE, 0.0,
     SIG_THRUST_INST],
], dtype=np.float64)
PROFILE_NAMES = ["motor-only (ignition delay + slight thrust variation + roll)",
                 "full (adds wind, gusts, mass/Cd, nozzle bias, sensor errors)",
                 "full but NO ROLL (profile 1 with the airframe held in yaw)",
                 "ablation: full, roll, NO nozzle bias",
                 "ablation: full, no roll, NO nozzle bias"]

# Terminal descent phase (stage 4+)
H_TERM = 3.00            # altitude at which the terminal law starts contributing [m]
A_TERM = 8.00            # comfortable deceleration setting the descent-rate profile
KP_VZ = 3.00             # descent-rate tracking gain

# Horizontal wind-trim integral gain (optional)
KI_VX = 0.55

# Attitude-bandwidth schedule (fitted by tools/precalibrate.py, applied pre-flight)
WN_REF_VZ = 45.0         # entry speed the base bandwidth refers to [m/s]
WN_MIN, WN_MAX = 4.0, 34.0
A_TERM_MAX = 70.0        # cap on commanded specific force [m/s^2]

# Result array widths. `out` is one row per flight, `telem` one row per recorded
# sample; both grew when the second horizontal axis arrived.
N_OUT = 21
N_TELEM = 17

# Landing gates
GATE_VZ = 3.00
GATE_VH = 0.75
GATE_TH = 10.0
GATE_OMEGA = 60.0        # deg/s, added: a vehicle may not be tumbling at touchdown
GATE_H = 0.25            # added: it must actually be ON THE GROUND

# ======================================================================
# --- MOTOR: SOLID grain with a thrust-diverting throttle clamp ---------
#
# The landing motor is a SOLID motor. Its throttle clamp diverts exhaust symmetrically to
# both sides, cutting axial thrust without producing a net side force. Three consequences,
# and they are the opposite of what a throttleable liquid engine would give:
#
#   1. The grain burns on its OWN schedule. Clamping does not slow it down, so thrust is
#      correctly a function of WALL-CLOCK burn time -- exactly as the original had it.
#   2. Diverted momentum is genuinely WASTED. Total delivered impulse is not conserved
#      under throttling, and part throttle does NOT extend the burn.
#   3. Therefore the burn duration is a HARD constraint: the whole landing must fit inside
#      ~1.7 s, and no amount of throttling buys more time.
#
# Mass flow follows the RAW (pre-clamp) thrust, because the grain regresses regardless of
# where the exhaust is pointed. The original used the post-clamp thrust, which understates
# propellant consumption whenever the clamp is active.
#
# `tau` below is normalised burn progress in [0, 1] -- wall-clock burn time divided by the
# dispersed burn duration. It advances at a rate set only by the grain, never by the clamp.
# ======================================================================
# ======================================================================
# MEASURED STATIC FIRE.  Not a design curve -- this is the vehicle's own landing
# motor on the test stand, and it replaces the placeholder that preceded it.
#
# The stand reported, for each fraction of peak thrust, the instants the thrust
# crossed that level going up and coming back down, timed from the IGNITION
# COMMAND:
#
#      % of peak     N      rise [s]   decay [s]
#          5        6.02     1.4500     4.0633
#         10       12.04     1.5000     3.9964
#         25       30.10     1.5643     3.7841
#         50       60.20     1.5914     3.5436
#         75       90.31     1.7555     3.2416
#         90      108.37     1.8732     3.0369
#         95      114.39     1.9048     2.9239
#        100      120.41     2.7047     2.7047
#
# Two things in that table are load-bearing and neither was in the old model.
#
# FIRST, THE 1.45 s. That is not burn time, it is the igniter: 1.45 s passes
# between the command and 5 % of thrust, and it varies from 1.30 to 1.85 s. The
# placeholder assumed 0.10-0.30 s. At 40 m/s a 1.4 s lead is 66 m of altitude,
# which is most of the guidance envelope -- see IGN_DELAY_LO/HI and RESULTS.md.
#
# SECOND, THE PEAK IS HALF what was assumed: 120.41 N against 230 N, so the
# thrust-to-weight falls from 7.3 to 3.8 and the peak net deceleration from 62 to
# 28 m/s^2. The burn is 56 % longer, and the total impulse 222 N.s rather than 287.
#
# Below, the curve is re-referenced to THRUST ONSET rather than to the command,
# so tau = 0 is when thrust starts and the 1.40 s of nothing before it lives in
# IGN_DELAY. The two end points at zero are a linear extrapolation of the
# measured 5-10 % segments -- the stand did not resolve below 5 % -- and they
# carry 0.35 N.s between them, 0.16 % of the total.
# ======================================================================
_CURVE = np.array([
    [0.0000,   0.00],      # extrapolated onset (measured 5 % is 50 ms later)
    [0.0500,   6.02],      #   5 %
    [0.1000,  12.04],      #  10 %
    [0.1643,  30.10],      #  25 %
    [0.1914,  60.20],      #  50 %
    [0.3555,  90.31],      #  75 %
    [0.4732, 108.37],      #  90 %
    [0.5048, 114.39],      #  95 %
    [1.3047, 120.41],      # 100 %, a broad flat maximum
    [1.5239, 114.39],      #  95 %
    [1.6369, 108.37],      #  90 %
    [1.8416,  90.31],      #  75 %
    [2.1436,  60.20],      #  50 %
    [2.3841,  30.10],      #  25 %
    [2.5964,  12.04],      #  10 %
    [2.6633,   6.02],      #   5 %
    [2.7302,   0.00],      # extrapolated tail-off
], dtype=np.float64)


def _build_motor_tables(curve):
    """Tabulate thrust against NORMALISED burn time tau = t / burn_duration.

    Both zero-thrust end points are kept: on a time clock they are the real ignition
    transient and tail-off, and neither causes trouble because tau advances on the grain's
    own schedule rather than on delivered thrust.
    """
    t, f = curve[:, 0], curve[:, 1]
    cum = np.zeros(len(t))
    for i in range(1, len(t)):
        cum[i] = cum[i - 1] + 0.5 * (f[i] + f[i - 1]) * (t[i] - t[i - 1])
    return (t / t[-1]).copy(), f.copy(), cum[-1], t[-1]


XI_TAB, F_TAB, I_TOTAL, NOMINAL_BURN_T = _build_motor_tables(_CURVE)
# propellant consumed per N.s of RAW impulse -- a property of the grain, not of the clamp
MASS_PER_IMPULSE = M_PROP / I_TOTAL


@njit(cache=True, inline='always')
def thrust_ref(xi):
    """Un-clamped reference thrust at normalised burn progress tau in [0, 1]."""
    if xi < 0.0:
        return 0.0
    if xi >= 1.0:
        return 0.0
    for i in range(XI_TAB.shape[0] - 1):
        if XI_TAB[i] <= xi <= XI_TAB[i + 1]:
            span = XI_TAB[i + 1] - XI_TAB[i]
            if span <= 1e-12:
                return F_TAB[i + 1]
            w = (xi - XI_TAB[i]) / span
            return F_TAB[i] + (F_TAB[i + 1] - F_TAB[i]) * w
    return 0.0


@njit(cache=True, inline='always')
def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


@njit(cache=True, inline='always')
def clampf(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


# ======================================================================
# --- GUIDANCE: commanded tilt -----------------------------------------
# ONE function, called by both the plant and the planner's projection. In the original
# the two carried separate copies of the tilt law, so the planner could never account for
# what the vehicle was actually going to do. Sharing it is what keeps the plan honest.
#
# Note on the ZEV gain: for a terminal VELOCITY constraint with free final position, the
# minimum-effort solution really is a = -v/t_go, so the original's gain of 1 was already
# optimal and is kept. The improvements here are (a) crediting the drag that is already
# decelerating the vehicle, so the law stops over-tilting and over-throttling, and
# (b) optional position control, which is a new capability rather than a fix.
# ======================================================================
@njit(cache=True, inline='always')
def guidance_dir(h, vx, vy, vz, mass, cd, dragcomp, pos_ctl, dx, dy,
                 ax_bias, ay_bias):
    """Commanded thrust direction as a UNIT VECTOR (ux, uy, uz), plus t_go.

    Carrying a direction instead of a pair of Euler angles is what makes this law
    identical in 2-D and 3-D: the two horizontal channels enter symmetrically, there
    is no angle to wrap and no gimbal lock. The planar case is recovered exactly by
    passing vy = dy = ay_bias = 0, which is how the planner's projection uses it and
    how the 2-D results are reproduced.

    With the yaw axis held at zero the horizontal channels are independent through
    the law itself. They couple only through |v| in the drag terms and through the
    tilt limit, which is applied to the horizontal MAGNITUDE -- a cone about the
    vertical, so the limit is the same in every azimuth rather than a square.
    """
    svz = abs(vz) if abs(vz) > 0.5 else 0.5
    hh = h if h > 0.1 else 0.1
    t_go = 2.0 * hh / svz
    if t_go < 0.25:
        t_go = 0.25

    if pos_ctl:
        # classic ZEM/ZEV for terminal position + velocity: a = -6dx/tgo^2 - 4dv/tgo
        req_ax = -6.0 * dx / (t_go * t_go) - 4.0 * vx / t_go
        req_ay = -6.0 * dy / (t_go * t_go) - 4.0 * vy / t_go
    else:
        req_ax = -vx / t_go
        req_ay = -vy / t_go
    # steady-state trim (wind). The pure ZEV term vanishes as v_h -> 0, so it cannot
    # hold a tilt against a persistent aero side force: in a steady wind the vehicle
    # drifts downwind and parks on a standing horizontal-velocity error. An integral
    # of that velocity supplies the standing tilt needed.
    req_ax += ax_bias
    req_ay += ay_bias
    req_az = abs(vz) / t_go + G

    if dragcomp:
        v = math.sqrt(vx * vx + vy * vy + vz * vz)
        if v > 0.01:
            df = 0.5 * RHO * AREA * cd * v * v
            req_ax += df * vx / v / mass      # drag already fights vx: ask thrust for less
            req_ay += df * vy / v / mass
            req_az += df * vz / v / mass      # vz < 0 while descending -> lowers demand

    if req_az < 0.1:
        req_az = 0.1
    max_tilt = math.radians(clampf(h * 3.0 + 5.0, 0.0, 45.0))
    tmax = math.tan(max_tilt)
    rh = math.sqrt(req_ax * req_ax + req_ay * req_ay)
    if rh > tmax * req_az and rh > 1e-12:
        s = tmax * req_az / rh
        req_ax *= s
        req_ay *= s
    n = math.sqrt(req_ax * req_ax + req_ay * req_ay + req_az * req_az)
    return req_ax / n, req_ay / n, req_az / n, t_go


# ======================================================================
# --- BODY FRAME -------------------------------------------------------
# Attitude is carried as TWO body-fixed unit vectors, never as Euler angles:
#
#   b   the thrust axis (the direction thrust pushes the vehicle)
#   g   a transverse reference axis, perpendicular to b, fixed IN THE AIRFRAME
#
# b alone was enough while the vehicle could not roll. It is not enough now. The two
# gimbal servos are bolted to the airframe, so when the airframe rotates about its own
# long axis the servo axes rotate with it, and a controller that assumed they were
# anchored to the world would steer into the wrong pair of channels -- smoothly, and
# with no symptom other than a landing in the wrong place. g is what pins them down.
#
# There is still no roll ACTUATOR. Nothing in this model produces a roll torque (the
# gimbal moment is (-L*b) x F and the aero moment is L_CP*(b x F_normal), both
# perpendicular to b), so the roll rate is whatever the vehicle arrived with and it
# stays that way for the whole burn. What roll does do is couple the two transverse
# channels gyroscopically -- see the plant.
# ======================================================================
@njit(cache=True, inline='always')
def gimbal_basis(bx, by, bz, gx, gy, gz):
    """Orthonormal basis (u1, u2) of the plane perpendicular to the thrust axis.

    u1 is g made exactly perpendicular to b, u2 completes the frame right-handed.
    These are the two axes the gimbal servos act in, and because g is body-fixed they
    rotate with the airframe -- which is the whole point.

    With no roll and g starting along +x this reduces to the previous definition (the
    perpendicular direction whose azimuth is +x), so the planar and non-rolling results
    are unchanged.
    """
    d = gx * bx + gy * by + gz * bz
    ax = gx - d * bx
    ay = gy - d * by
    az = gz - d * bz
    n = math.sqrt(ax * ax + ay * ay + az * az)
    if n < 1e-6:
        # g has collapsed onto b, which cannot happen in flight but can happen to a
        # caller passing garbage. Fall back to the world-x projection.
        ax, ay, az = 1.0 - bx * bx, -bx * by, -bx * bz
        n = math.sqrt(ax * ax + ay * ay + az * az)
        if n < 1e-6:
            ax, ay, az, n = -by * bx, 1.0 - by * by, -by * bz, 1.0
            n = math.sqrt(ax * ax + ay * ay + az * az)
    u1x, u1y, u1z = ax / n, ay / n, az / n
    return (u1x, u1y, u1z,
            by * u1z - bz * u1y,      # u2 = b x u1
            bz * u1x - bx * u1z,
            bx * u1y - by * u1x)


# ======================================================================
# --- TERMINAL DESCENT THROTTLE ----------------------------------------
# Also shared between plant and planner. Two properties make it safe:
#
#  * it tracks a descent-rate PROFILE vz_ref = -sqrt(2*a*h), so the target rate goes to
#    zero with altitude instead of the t_go law's singular 2h/|vz|;
#  * it is floored by the deceleration that stopping at the pad actually requires, and
#    the caller only ever takes max(plan, terminal). A naive version that simply replaced
#    the plan's throttle below 3 m cut thrust while the vehicle was still doing -15 m/s
#    and drove it into the ground at -10 m/s with 47 % of the propellant unused.
# ======================================================================
@njit(cache=True, inline='always')
def terminal_throttle(h, vz, mass, thrust_avail):
    hh = h if h > 0.05 else 0.05
    vz_ref = -clampf(math.sqrt(2.0 * A_TERM * hh), 0.8, 2.5)
    a_cmd = G + KP_VZ * (vz_ref - vz)
    if a_cmd > A_TERM_MAX:
        a_cmd = A_TERM_MAX
    if thrust_avail < 1.0:
        return K_MIN
    return clampf(mass * a_cmd / thrust_avail, K_MIN, K_MAX)


@njit(cache=True, inline='always')
def terminal_active(h, vz):
    """Gate for the terminal law.

    Altitude alone is NOT enough. An earlier version engaged below 3 m regardless of
    speed, so it took over while the vehicle was still descending at 15 m/s and commanded
    a gentle 35 m/s^2 when stopping needed 72 -- and it also carried an unbounded
    G + vz^2/(2h) floor that pinned the throttle at maximum as h -> 0, draining the tank
    (93 % of flights ran dry). It may only contribute once the vehicle is actually slow
    enough for the profile to be trackable; above that, the plan stays in charge.
    """
    return h < H_TERM and vz > -6.0


# ======================================================================
# --- THROTTLE PLAN PARAMETERISATION -----------------------------------
# Unchanged in spirit from the original: one scalar p in [0,4] fills four throttle
# segments from the END of the burn backwards, so low p = "coast then slam", high p =
# "full thrust throughout". That is the right family for a fuel-optimal suicide burn and
# it is monotone in p, which is what makes a 1-D root find valid.
# Segments are now spanned over REMAINING PROPELLANT, not remaining wall-clock time.
# ======================================================================
@njit(cache=True)
def p_to_k_array(p):
    k = np.empty(4, dtype=np.float64)
    for i in range(4):
        k[i] = K_MIN
    for i in range(4):
        idx = 3 - i
        fill = p - i
        if fill >= 1.0:
            k[idx] = K_MAX
        elif fill > 0.0:
            k[idx] = K_MIN + (K_MAX - K_MIN) * fill
    return k


@njit(cache=True, inline='always')
def k_from_plan(xi, k_param, xi_start):
    if xi >= 1.0:
        return K_MIN
    span = 1.0 - xi_start
    if span < 1e-6:
        return k_param[3]
    seg = int((xi - xi_start) / (span / 4.0))
    if seg < 0:
        seg = 0
    if seg > 3:
        seg = 3
    return k_param[seg]


# ======================================================================
# --- TRAJECTORY PROJECTION (planner's internal model) -----------------
#
# THE PROJECTION STAYS PLANAR EVEN THOUGH THE VEHICLE FLIES IN 3-D, and that is a
# result rather than a shortcut. Both horizontal accelerations the projection applies
# -- the ZEV term -v_h/t_go and drag -- are anti-parallel to the horizontal velocity,
# so its DIRECTION never changes along a projected trajectory. The whole problem
# therefore lives in the vertical plane containing the current horizontal velocity,
# and `vx0` below is the horizontal SPEED in that plane.
#
# This matters for the flight computer: adding the second TVC axis does not add a
# single arithmetic operation to the planner, which is the expensive part.
# (The one exception is ZEM/ZEV position control, where the divert direction and the
# velocity direction differ; it is off by default and documented at its call site.)
#
# Returns a SIGNED, CONTINUOUS, MONOTONE-IN-p miss measure:
#    > 0 : arrested the descent this many metres ABOVE the pad
#    < 0 : reached the pad still moving, expressed as the extra altitude that
#          would have been needed to stop  (-vz^2 / 2g)
# Both branches -> 0 at a perfect landing, so a root find on it is well posed.
# Exits the instant it touches the ground (the original integrated on to -1000 m).
# ======================================================================
@njit(cache=True)
def project_miss(h0, vx0, vz0, xi0, mass0, act_k0, k_param, xi_start,
                 isp_scale, flevel_scale, cd, dt, dragcomp, pos_ctl, x_rel, terminal,
                 ax_bias):
    h, vx, vz = h0, vx0, vz0
    xi, mass, act_k = xi0, mass0, act_k0
    dx = x_rel
    # isp_scale = total-impulse scale (grain), flevel_scale = burn-RATE scale.
    # A hotter grain burns faster and harder: thrust scales by isp*rate, duration by 1/rate.
    f_scale = isp_scale * flevel_scale
    tau_rate = flevel_scale / NOMINAL_BURN_T
    kd_area = 0.5 * RHO * AREA * cd
    t = 0.0
    while t < 12.0:
        tgt_k = k_from_plan(xi, k_param, xi_start)
        t_avail = f_scale * thrust_ref(xi)
        if terminal and terminal_active(h, vz):
            k_t = terminal_throttle(h, vz, mass, t_avail)
            if k_t > tgt_k:
                tgt_k = k_t
        else:
            v_imp = math.sqrt(vx * vx + vz * vz + 2.0 * G * (h if h > 0.0 else 0.0))
            if v_imp < 1.75 or vz >= 0.0:
                tgt_k = K_MIN
        # throttle slew (rate limit only; the plant also has an accel limit)
        dk = THROTTLE_SPEED * dt
        if tgt_k - act_k > dk:
            act_k += dk
        elif act_k - tgt_k > dk:
            act_k -= dk
        else:
            act_k = tgt_k

        raw = f_scale * thrust_ref(xi)
        thrust = act_k * raw

        v_rel = math.sqrt(vx * vx + vz * vz)
        drag = kd_area * v_rel * v_rel
        ddx = ddz = 0.0
        if v_rel > 0.01:
            ddx = -drag * vx / v_rel
            ddz = -drag * vz / v_rel

        # exactly the tilt law the vehicle will fly (shared function, no duplicate copy)
        ux, _uy, uz, _tg = guidance_dir(h, vx, 0.0, vz, mass, cd, dragcomp,
                                        pos_ctl, dx, 0.0, ax_bias, 0.0)

        ax = (thrust * ux + ddx) / mass
        az = (thrust * uz + ddz) / mass - G

        nvz = vz + az * dt
        nh = h + vz * dt
        if nvz >= 0.0 and vz < 0.0:
            f = -vz / (nvz - vz)
            return h + vz * dt * f
        if nh <= 0.0:
            f = h / (-vz * dt) if vz < -1e-9 else 0.0
            vz_at = vz + az * dt * f
            return -(vz_at * vz_at) / (2.0 * G)
        h = nh
        dx += vx * dt
        vx += ax * dt
        vz = nvz
        # the grain regresses on its own schedule, whatever the clamp is doing
        if xi < 1.0:
            xi += tau_rate * dt
            if xi > 1.0:
                xi = 1.0
            mass -= raw * MASS_PER_IMPULSE * dt
            if mass < M_DRY:
                mass = M_DRY
        t += dt
    return h


# ======================================================================
# --- PLAN SOLVERS ------------------------------------------------------
# ======================================================================
@njit(cache=True)
def solve_p_bisect(h, vx, vz, xi, mass, act_k, xi_start, isp, flev, cd, iters,
                   dragcomp, pos_ctl, x_rel, terminal, ax_bias):
    """Original approach: fixed-iteration bisection on [0,4]."""
    lo, hi = 0.0, 4.0
    m_hi = project_miss(h, vx, vz, xi, mass, act_k, p_to_k_array(hi), xi_start,
                        isp, flev, cd, 0.02, dragcomp, pos_ctl, x_rel, terminal, ax_bias)
    if m_hi < 0.0:
        return 4.0, 1                      # infeasible even at full thrust
    m_lo = project_miss(h, vx, vz, xi, mass, act_k, p_to_k_array(lo), xi_start,
                        isp, flev, cd, 0.02, dragcomp, pos_ctl, x_rel, terminal, ax_bias)
    if m_lo > 0.0:
        return 0.0, 2                      # even idle overshoots -> too early
    best = 4.0
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        m = project_miss(h, vx, vz, xi, mass, act_k, p_to_k_array(mid), xi_start,
                         isp, flev, cd, 0.02, dragcomp, pos_ctl, x_rel, terminal, ax_bias)
        if m > 0.0:
            hi = mid
        else:
            lo = mid
            best = mid
    return best, 0


@njit(cache=True)
def solve_p_illinois(h, vx, vz, xi, mass, act_k, xi_start, isp, flev, cd,
                     h_target, warm_p, has_warm, dragcomp, pos_ctl, x_rel, terminal,
                     ax_bias):
    """Safeguarded false-position (Illinois) root find on miss(p) = h_target.

    Same bracket, but converges in a handful of projections instead of a fixed 25,
    and accepts a warm start from the previous replan.
    """
    lo, hi = 0.0, 4.0
    f_lo = project_miss(h, vx, vz, xi, mass, act_k, p_to_k_array(lo), xi_start,
                        isp, flev, cd, 0.02, dragcomp, pos_ctl, x_rel, terminal, ax_bias) - h_target
    if f_lo > 0.0:
        return 0.0, 2
    f_hi = project_miss(h, vx, vz, xi, mass, act_k, p_to_k_array(hi), xi_start,
                        isp, flev, cd, 0.02, dragcomp, pos_ctl, x_rel, terminal, ax_bias) - h_target
    if f_hi < 0.0:
        return 4.0, 1

    # a warm start that still brackets lets us shrink the interval for free
    if has_warm:
        pw = clampf(warm_p, 0.05, 3.95)
        f_w = project_miss(h, vx, vz, xi, mass, act_k, p_to_k_array(pw), xi_start,
                           isp, flev, cd, 0.02, dragcomp, pos_ctl, x_rel, terminal, ax_bias) - h_target
        if f_w < 0.0:
            lo, f_lo = pw, f_w
        else:
            hi, f_hi = pw, f_w

    p = 0.5 * (lo + hi)
    for _ in range(12):
        if hi - lo < 1e-4:
            break
        den = f_hi - f_lo
        if abs(den) < 1e-12:
            p = 0.5 * (lo + hi)
        else:
            p = lo + (hi - lo) * (-f_lo) / den
            # keep the iterate strictly inside the bracket
            edge = 0.05 * (hi - lo)
            p = clampf(p, lo + edge, hi - edge)
        f_p = project_miss(h, vx, vz, xi, mass, act_k, p_to_k_array(p), xi_start,
                           isp, flev, cd, 0.02, dragcomp, pos_ctl, x_rel, terminal, ax_bias) - h_target
        if f_p < 0.0:
            lo, f_lo = p, f_p
            f_hi *= 0.5                     # Illinois: halve the stale side
        else:
            hi, f_hi = p, f_p
            f_lo *= 0.5
    return p, 0


# ======================================================================
# --- IGNITION ALTITUDE / TIME -----------------------------------------
# ======================================================================
@njit(cache=True)
def freefall_to(h_target, vx0, vz0, cd, dt):
    """COUPLED 2-D drag freefall from H_START down to h_target.

    The original propagated vx with a decoupled 1-D law, over-predicting the horizontal
    velocity at ignition by up to ~9 % because it ignored |v| in the drag magnitude.
    """
    h, vx, vz, t = H_START, vx0, vz0, 0.0
    kd = 0.5 * RHO * AREA * cd / M_INITIAL
    while h > h_target and t < 20.0:
        v = math.sqrt(vx * vx + vz * vz)
        ax = -kd * v * vx
        az = -kd * v * vz - G
        vxm = vx + 0.5 * ax * dt
        vzm = vz + 0.5 * az * dt
        vm = math.sqrt(vxm * vxm + vzm * vzm)
        h += vzm * dt
        vx += -kd * vm * vxm * dt
        vz += (-kd * vm * vzm - G) * dt
        t += dt
    return vx, vz, t


@njit(cache=True)
def find_ignition(vx0, vz0, cd, delay_est, robust, dragcomp, terminal):
    """Choose the commanded ignition altitude and the matching command TIME.

    robust=False reproduces the original margin: a 'worst-case delay x initial vz' pad,
    computed from the velocity at 85 m rather than at the ignition point.
    robust=True keeps the WORST-CASE delay but evaluates the fall distance correctly, at
    the velocity actually reached at the burn altitude and including the 0.5*g*t^2 term.

    Sizing this pad for the MEAN delay instead is a trap, and an earlier version of this
    file fell into it. A hoverslam is asymmetric: igniting too HIGH is recoverable (the
    replanner just throttles down), igniting too LOW is not recoverable at all. So the
    margin must cover the worst case, and the correct evaluation makes it ~12 % LARGER
    than the original's, not smaller -- the original under-sized it by using the velocity
    at 85 m in place of the (higher) velocity at the ignition altitude.
    """
    # smallest altitude from which a near-full-throttle burn can still stop the vehicle
    lo, hi = 0.0, H_START
    best = H_START
    k_arr = p_to_k_array(3.6)
    for _ in range(34):
        mid = 0.5 * (lo + hi)
        vxi, vzi, _ = freefall_to(mid, vx0, vz0, cd, 0.002)
        miss = project_miss(mid, vxi, vzi, 0.0, M_INITIAL, 0.6, k_arr, 0.0,
                            1.0, 1.0, cd, 0.02, dragcomp, False, 0.0, terminal, 0.0)
        if miss < 0.0:
            lo = mid
        else:
            hi = mid
            best = mid

    if robust:
        _, vz_at, _ = freefall_to(best, vx0, vz0, cd, 0.002)
        pad = abs(vz_at) * delay_est + 0.5 * G * delay_est * delay_est
        h_cmd = best + pad
    else:
        # The non-robust margin: worst-case delay times the velocity AT H_START.
        # The defect it models is evaluating the fall at the entry velocity rather
        # than at the (higher) velocity reached at the burn altitude, and that defect
        # is the point -- it is what separates stages 0-2 from stage 3.
        #
        # The delay itself must be the real one. It was written as a literal 0.30 s,
        # which was the igniter of the day; against the measured 1.25-1.80 s igniter
        # that formula puts light-up below ground level and stages 0-2 never fire at
        # all, which turns the whole ladder into a comparison of nothing.
        v_avg = vz0 - G * (0.5 * IGN_DELAY_HI)
        h_cmd = best + abs(v_avg) * IGN_DELAY_HI
    if h_cmd > H_START - 1.0:
        h_cmd = H_START - 1.0
    _, _, t_cmd = freefall_to(h_cmd, vx0, vz0, cd, 0.002)
    return h_cmd, t_cmd, best


# ======================================================================
# --- THE PLANT + THE SIX CONTROL STAGES -------------------------------
#
# stage 0  BASELINE  : PID(theta) -> servo angle directly; aero feedforward with the
#                      original 0.583x arm error; ZEV tilt with gain 1/t_go.
# stage 1  +DYNINV   : identical command, then rescaled by T_REF/T_est so the attitude
#                      loop gain stops varying with thrust (the 10-230x problem).
# stage 2  +FULL FF  : aero torque cancelled with the correct arm, plus a commanded
#                      angular-acceleration feedforward.
# stage 3  +CASCADE  : PID replaced by an outer attitude-P / inner rate-P loop
#                      parameterised by (omega_n, zeta) with integral trim.
# stage 4  +GUIDANCE : tilt law credits the drag that is already decelerating the
#                      vehicle (so it stops over-tilting), plus a closed-loop
#                      constant-velocity terminal descent replacing the open-loop
#                      "cut to idle" that left the last metre uncontrolled.
# stage 5  +PLANNER  : Illinois root find with warm start, altitude margin in the plan,
#                      thrust estimated from the IMU instead of read from the truth,
#                      and the ignition pad computed at the burn altitude.
#
# pos_ctl is an ORTHOGONAL option, not a rung on the ladder: it swaps the velocity-only
# ZEV law for full ZEM/ZEV position control. That buys landing-point accuracy and costs
# vertical margin, and since the original success criteria never scored landing position
# it is measured separately rather than folded into the headline number.
# ======================================================================
@njit(cache=True)
def fly(stage, seed, vh0, vz0, kp, ki, kd, omega_n, zeta, ki_att, opts,
        ff_arm_scale, honest, profile, record, telem):
    """Fly one 3-D scenario.

    `vh0` is the horizontal SPEED at H_START; its azimuth is drawn per flight, as is
    the wind's, so the Monte Carlo covers relative geometries rather than one plane.

    Attitude is the body-axis unit vector b, angular velocity the vector w. The yaw
    axis is held at zero, which here is exact rather than assumed: every torque in
    this model is perpendicular to b, so a vehicle that starts with no roll rate
    never acquires one. Two gimbal axes are then enough to control the attitude.
    """
    np.random.seed(seed)

    # ---- draw the dispersions (identical for every stage at a given seed) ----
    d_isp = DISP[profile, 0]
    d_flev = DISP[profile, 1]
    d_mdry = DISP[profile, 2]
    d_cd = DISP[profile, 3]
    d_noz = DISP[profile, 4]
    d_wind = DISP[profile, 5]
    d_gust = DISP[profile, 6]
    d_gyb = DISP[profile, 7]
    d_gyn = DISP[profile, 8]
    d_align = DISP[profile, 9]
    d_hb = DISP[profile, 10]
    d_hn = DISP[profile, 11]
    d_vn = DISP[profile, 12]
    d_an = DISP[profile, 13]
    d_att = DISP[profile, 14]
    d_attn = DISP[profile, 15]
    d_roll = DISP[profile, 16]
    d_thr_i = DISP[profile, 17]

    isp_s = 1.0 + d_isp * np.random.normal()       # total-impulse scale (grain energy)
    flev_s = 1.0 + d_flev * np.random.normal()      # burn-RATE scale (grain temperature)
    if flev_s < 0.7:
        flev_s = 0.7
    f_scale = isp_s * flev_s                        # thrust magnitude scale
    tau_rate = flev_s / NOMINAL_BURN_T              # normalised burn progress per second
    m_dry = M_DRY * (1.0 + d_mdry * np.random.normal())
    cd = CD_AXIAL * (1.0 + d_cd * np.random.normal())
    if cd < 0.3:
        cd = 0.3
    # --- 3-D geometry draws ---
    # Every quantity that was a scalar in the plane is now a horizontal VECTOR. Each
    # gets its per-axis sigma divided by sqrt(2), so the total magnitude keeps the
    # variance the planar model specified: the move to 3-D adds a degree of freedom,
    # it does not quietly double the disturbance.
    R2 = 0.7071067811865476
    ent_az = 2.0 * math.pi * np.random.random()     # azimuth of the entry velocity
    wind_az = 2.0 * math.pi * np.random.random()    # azimuth of the steady wind
    # Roll: a rate the vehicle inherited, in either direction, plus the phase it
    # happened to be at when guidance took over. Neither is controllable yet.
    roll_rate = math.radians(d_roll * np.random.random())
    if np.random.random() < 0.5:
        roll_rate = -roll_rate
    roll_ph0 = 2.0 * math.pi * np.random.random()
    noz_b1 = math.radians(d_noz * R2 * np.random.normal())
    noz_b2 = math.radians(d_noz * R2 * np.random.normal())
    wind_mag = d_wind * np.random.normal()
    wind_mx = wind_mag * math.cos(wind_az)
    wind_my = wind_mag * math.sin(wind_az)
    gyro_b1 = math.radians(d_gyb * R2 * np.random.normal())
    gyro_b2 = math.radians(d_gyb * R2 * np.random.normal())
    align_1 = math.radians(d_align * R2 * np.random.normal())
    align_2 = math.radians(d_align * R2 * np.random.normal())
    att_e1 = math.radians(d_att * R2 * np.random.normal())   # bounded fused-attitude
    att_e2 = math.radians(d_att * R2 * np.random.normal())   # offset, 2 components
    h_bias = d_hb * np.random.normal()
    ign_delay = IGN_DELAY_LO + (IGN_DELAY_HI - IGN_DELAY_LO) * np.random.random()
    delay_mean = 0.5 * (IGN_DELAY_LO + IGN_DELAY_HI)
    delay_half = 0.5 * (IGN_DELAY_HI - IGN_DELAY_LO)
    ign_cmd_t = -1.0
    gust_x, gust_y = 0.0, 0.0
    thr_dev = 0.0            # instantaneous thrust deviation, OU, bounded

    robust_plan = stage >= 3
    use_dragcomp = stage >= 3
    use_cascade = stage >= 2
    use_dyninv = stage >= 1
    # ZEM/ZEV position control earns its place on the ladder by measurement: it more than
    # doubles the strict success rate. The reason is worth stating, because it is NOT
    # mainly about landing accuracy. Under a steady wind the vehicle needs a STANDING tilt
    # to hold zero ground velocity, and the pure ZEV term -vx/t_go cannot supply one (it
    # vanishes as vx -> 0). The -6*dx/t_go^2 position term does, because drift accumulates
    # into dx. It is a better source of that trim than an integral of vx, which measured
    # worse in both profiles: the integral adds lag and parks |vx| on a non-zero offset.
    use_posctl = (opts & 8) != 0
    # Ideas that MEASURED AS HARMFUL and are therefore options, not rungs. They stay in the
    # code so the rejection is reproducible rather than a claim:
    #   cmdff    - command rate/accel feedforward: even low-passed it degraded |theta|
    #              (penalty 2.71 -> 4.88) because the command itself is rebuilt at 10 Hz.
    #   terminal - constant-velocity terminal descent: hurt touchdown speed
    #              (p95 |vz| 1.58 -> 8.72 m/s); the plan already lands the vehicle.
    #   margin   - solving the plan to 0.35 m instead of 0.0 made the planner HOVER at
    #              0.35 m and drained the tank on 40/40 flights.
    use_windtrim = (opts & 16) != 0
    # OPT_GYROD: keep the single-loop PID but take the derivative from the GYRO
    # instead of differencing the attitude error. This separates 'use a rate sensor'
    # from 'restructure into a cascade', so the cascade's win is not measured against
    # a strawman that differentiates noisy attitude at 200 Hz.
    use_gyro_d = (opts & 32) != 0
    # OPT_ALTIGN: fire the igniter when the PREDICTED altitude one mean-delay ahead
    # reaches the target, instead of at a pre-computed clock time. The pad then only has
    # to cover the delay SPREAD (+/-0.1 s) rather than the worst case (0.3 s), which is
    # what forces the early clamping that wastes 20-35 m/s of grain impulse.
    use_altign = (opts & 64) != 0
    # OPT_IGNPAD_HIGH: restore the OLD ignition pad, biased high by half the delay
    # spread. It is an option now rather than the default because the measured motor
    # inverted the asymmetry it was built on.
    #
    # The high pad existed because a hoverslam used to be asymmetric: igniting too
    # high was recoverable by clamping down, igniting too low was not. That held at a
    # thrust/weight of 7.3 with a 1.75 s burn. The measured motor has a 2.73 s burn
    # that cannot be shortened, a tail that falls below vehicle weight for the last
    # ~13 % of the curve, and a thrust/weight of 3.8 -- so the clamp can no longer
    # stretch the schedule far. Light high and the vehicle arrests at altitude with no
    # motor left, then falls the rest of the way. Both directions now hurt, so the
    # trigger is CENTRED by default. Measured at 120 m entry: 6.5 % biased high,
    # 14.2 % centred.
    use_ignpad_high = (opts & 256) != 0
    # OPT_NOGYRO: switch OFF the gyroscopic decoupling feedforward, so the cost of the
    # spin can be measured against the cost of not compensating for it. The term is on
    # by default; this exists to price it rather than to assume it.
    no_gyroff = (opts & 128) != 0
    use_cmdff = (opts & 1) != 0
    use_terminal = (opts & 2) != 0
    use_margin = (opts & 4) != 0
    # `honest` is NOT a rung on the ladder. Stages 0-5 all inherit the original's
    # privileged knowledge of the realised motor and its noise-free state, so the ladder
    # measures algorithms against algorithms. Passing honest=True removes those cheats
    # (nominal motor in the planner, thrust inferred from the IMU, guidance on the
    # filtered noisy nav solution) and reports what the flight code would really face.
    use_imu_thrust = honest

    delay_est = IGN_DELAY_HI      # worst case: igniting too low is unrecoverable
    # The ignition search is planar and exact in 3-D: it flies the projection, whose
    # horizontal velocity direction is invariant, so only the SPEED matters.
    h_cmd, t_cmd, h_min = find_ignition(vh0, vz0, CD_AXIAL, delay_est, robust_plan,
                                        use_dragcomp, use_terminal)
    t_ign = t_cmd + ign_delay
    h_target_plan = 0.35 if use_margin else 0.0

    # ---- state ----
    mass = m_dry + M_PROP
    h, pos_x, pos_y = H_START, 0.0, 0.0
    vx = vh0 * math.cos(ent_az)
    vy = vh0 * math.sin(ent_az)
    vz = vz0
    # trim the initial attitude into the RELATIVE wind: b points along -v_rel, i.e.
    # the nose (the leading end) is aligned with the flight path.
    r_x, r_y, r_z = -(vx - wind_mx), -(vy - wind_my), -vz
    r_n = math.sqrt(r_x * r_x + r_y * r_y + r_z * r_z)
    bx, by, bz = r_x / r_n, r_y / r_n, r_z / r_n
    # Body-fixed transverse reference axis, at a random roll phase. Built by taking the
    # world-x projection perpendicular to b and rotating it through roll_ph0 about b.
    p1x, p1y, p1z, p2x, p2y, p2z = gimbal_basis(bx, by, bz, 1.0, 0.0, 0.0)
    cph, sph = math.cos(roll_ph0), math.sin(roll_ph0)
    gx = p1x * cph + p2x * sph
    gy = p1y * cph + p2y * sph
    gz = p1z * cph + p2z * sph
    # Angular velocity now has a component ALONG b -- the roll rate -- which the gimbal
    # cannot touch. The transverse part is what the attitude loop controls.
    wx, wy, wz = roll_rate * bx, roll_rate * by, roll_rate * bz
    xi = 0.0

    # ---- estimator ----
    bex, bey, bez = bx, by, bz
    gex, gey, gez = gx, gy, gz
    xi_est = 0.0
    t_est_thrust = 0.0
    a_axial_f = 0.0
    flev_est = 1.0            # learned thrust-level scale factor (IMU trims the model)

    # ---- actuators: two servos, one per gimbal axis ----
    tvc1_pos, tvc1_vel = 0.0, 0.0
    tvc2_pos, tvc2_vel = 0.0, 0.0
    act_k, k_vel = 0.6, 0.0
    target_k = 0.6
    target_tvc1, target_tvc2 = 0.0, 0.0

    # ---- controller memory (all attitude quantities are now VECTORS) ----
    eix, eiy, eiz = 0.0, 0.0, 0.0        # integral of the attitude error
    pex, pey, pez = 0.0, 0.0, 0.0        # previous attitude error (for the PID's D)
    vx_int, vy_int = 0.0, 0.0            # integral of horizontal velocity -> wind trim
    ax_bias, ay_bias = 0.0, 0.0
    offx, offy, offz = 0.0, 0.0, 0.0     # low-passed command rate
    afx, afy, afz = 0.0, 0.0, 0.0        # low-passed command acceleration
    ucfx, ucfy, ucfz = 0.0, 0.0, 1.0     # filtered commanded direction
    upx, upy, upz = 0.0, 0.0, 1.0        # previous filtered command
    k_param = p_to_k_array(4.0)
    xi_plan_start = 0.0
    warm_p, has_warm = 2.0, False
    panic = False
    x_touch_target, y_touch_target = 0.0, 0.0
    committed = False

    engine_on = False
    t_total, t_burn = 0.0, 0.0
    step = 0
    n_tel = 0
    h_ign_actual = 0.0
    prop_out = False
    # --- delta-V budget accumulators, all in m/s, integrated over the burn ---
    # Exact identity (vertical channel):
    #   dvz_achieved = dv_raw - dv_clamp - dv_tilt + dv_aero - dv_grav
    # because  T*cos(th+d)/m = T_raw/m - (T_raw-T)/m - T*(1-cos(th+d))/m
    dv_raw = 0.0        # everything the grain could deliver along the body axis
    dv_clamp = 0.0      # thrown away sideways by the diverter clamp
    dv_tilt = 0.0       # vertical component lost to tilting (steering cost)
    dv_grav = 0.0       # gravity loss over the burn
    dv_aero = 0.0       # aero vertical force: a CREDIT while descending
    dv_coast = 0.0      # of dv_grav: the part accrued AFTER burnout (pure falling)
    vz_ign = 0.0
    min_h = H_START

    while t_total < 14.0:
        # ---------------- gust (Ornstein-Uhlenbeck, one process per axis) ----------
        g_sig = d_gust * R2 * math.sqrt(2.0 * DT_PHYS / TAU_GUST)
        gust_x += (-gust_x / TAU_GUST) * DT_PHYS + g_sig * np.random.normal()
        gust_y += (-gust_y / TAU_GUST) * DT_PHYS + g_sig * np.random.normal()
        wind_x = wind_mx + gust_x
        wind_y = wind_my + gust_y

        # ---------------- instantaneous thrust deviation (OU, bounded) ----------
        thr_dev += (-thr_dev / TAU_THRUST_INST) * DT_PHYS + d_thr_i * math.sqrt(
            2.0 * DT_PHYS / TAU_THRUST_INST) * np.random.normal()
        thr_dev = clampf(thr_dev, -MAX_THRUST_INST, MAX_THRUST_INST)

        # ---------------- ignition ----------------
        if use_altign and (not engine_on) and ign_cmd_t < 0.0 and step % CTRL_DIV == 0:
            hq = (h + h_bias) if use_imu_thrust else h
            vq = vz
            # Target altitude at the instant the motor actually lights, and the
            # predicted altitude one mean delay ahead. Both now carry the 0.5*g*t^2
            # term: at the old 0.2 s delay it was 0.2 m and could be waved away, at
            # the measured 1.5 s it is 11 m -- a third of a typical ignition height.
            pad_d = delay_half if use_ignpad_high else 0.0
            h_trig = h_min + abs(vq) * pad_d + 0.5 * G * pad_d * pad_d
            h_pred = hq + vq * delay_mean - 0.5 * G * delay_mean * delay_mean
            if h_pred <= h_trig:
                ign_cmd_t = t_total
        fire_t = (ign_cmd_t + ign_delay) if use_altign else t_ign
        if use_altign and ign_cmd_t < 0.0:
            fire_t = 1.0e9
        if (not engine_on) and t_total >= fire_t:
            engine_on = True
            h_ign_actual = h
            vz_ign = vz
            xi_plan_start = 0.0
            if use_posctl:
                # commit the touchdown point we are already heading for; asking for a
                # return to the origin from 15 m/s at 30 m would be an infeasible divert
                svz = abs(vz) if abs(vz) > 0.5 else 0.5
                lead = (2.0 * max(h, 0.1) / svz) * 0.5
                x_touch_target = pos_x + vx * lead
                y_touch_target = pos_y + vy * lead
                committed = True

        # ---------------- planner (10 Hz) ----------------
        if engine_on and step % PLAN_DIV == 0:
            hp = h + h_bias if use_imu_thrust else h
            # The projection is planar: reduce the horizontal state to its SPEED and,
            # for position control, the component of the offset along that direction.
            # (That last part is the one place the planar reduction is approximate,
            # because a divert need not be parallel to the velocity. OPT_POSCTL is off
            # by default and the residual is re-solved at 10 Hz.)
            vhp = math.sqrt(vx * vx + vy * vy)
            dxp = 0.0
            if use_posctl and committed:
                ox, oy = pos_x - x_touch_target, pos_y - y_touch_target
                dxp = (ox * vx + oy * vy) / vhp if vhp > 1e-6 else math.sqrt(ox * ox + oy * oy)
            ahp = math.sqrt(ax_bias * ax_bias + ay_bias * ay_bias)
            if vhp > 1e-6:
                ahp = (ax_bias * vx + ay_bias * vy) / vhp
            if robust_plan:
                isp_p = 1.0 if honest else isp_s
                flev_p = 1.0 if honest else flev_s
                cd_p = CD_AXIAL if honest else cd
                xi_p = xi_est if honest else xi
                p_val, status = solve_p_illinois(
                    hp, vhp, vz, xi_p, mass, act_k, xi_p,
                    isp_p, flev_p, cd_p, h_target_plan, warm_p, has_warm,
                    use_dragcomp, use_posctl and committed, dxp, use_terminal, ahp)
            else:
                # stages 0-4 keep the original's privileged knowledge of the realised
                # motor (isp_s, flev_s, cd) -- removing that cheat is a stage-5 change
                p_val, status = solve_p_bisect(
                    hp, vhp, vz, xi, mass, act_k, xi,
                    isp_s, flev_s, cd, 25,
                    use_dragcomp, use_posctl and committed, dxp, use_terminal, ahp)
            panic = (status == 1)
            k_param = p_to_k_array(4.0) if panic else p_to_k_array(p_val)
            xi_plan_start = (xi_est if honest else xi) if robust_plan else xi
            warm_p, has_warm = p_val, True

        # ---------------- estimator update ----------------
        # Body-perpendicular frame: the two gimbal axes, and also the frame the
        # attitude and gyro errors are expressed in. A gyro bias is fixed in the BODY,
        # so putting its components here (rather than in inertial axes) is what makes
        # it behave like a real bias.
        u1x, u1y, u1z, u2x, u2y, u2z = gimbal_basis(bx, by, bz, gx, gy, gz)

        gn1 = math.radians(d_gyn * R2 * np.random.normal())
        gn2 = math.radians(d_gyn * R2 * np.random.normal())
        gc1, gc2 = gyro_b1 + gn1, gyro_b2 + gn2
        gyx = wx + gc1 * u1x + gc2 * u2x
        gyy = wy + gc1 * u1y + gc2 * u2y
        gyz = wz + gc1 * u1z + gc2 * u2z

        # Fused AHRS: the absolute attitude error is BOUNDED (offset + noise), it does not
        # integrate away. A free-running gyro integration would misrepresent this vehicle,
        # whose attitude solution is corrected by baro/UWB/GPS/LiDAR fusion.
        # In 3-D the error is a small TILT of the estimated body axis, applied in the
        # perpendicular plane, so its magnitude is the total attitude error in any
        # azimuth rather than a per-axis one.
        ae1 = att_e1 + align_1 + math.radians(d_attn * R2 * np.random.normal())
        ae2 = att_e2 + align_2 + math.radians(d_attn * R2 * np.random.normal())
        bex = bx + ae1 * u1x + ae2 * u2x
        bey = by + ae1 * u1y + ae2 * u2y
        bez = bz + ae1 * u1z + ae2 * u2z
        b_en = math.sqrt(bex * bex + bey * bey + bez * bez)
        bex, bey, bez = bex / b_en, bey / b_en, bez / b_en
        # The same small rotation carries the reference axis, so the estimated body
        # frame stays a frame: g_est = g + eps x g with eps = ae2*u1 - ae1*u2, the
        # rotation vector that tilts b by (ae1, ae2). Getting this wrong would show up
        # as a roll-phase error, which is exactly the failure the reference axis exists
        # to prevent.
        epx = ae2 * u1x - ae1 * u2x
        epy = ae2 * u1y - ae1 * u2y
        epz = ae2 * u1z - ae1 * u2z
        gex = gx + (epy * gz - epz * gy)
        gey = gy + (epz * gx - epx * gz)
        gez = gz + (epx * gy - epy * gx)
        g_en = math.sqrt(gex * gex + gey * gey + gez * gez)
        gex, gey, gez = gex / g_en, gey / g_en, gez / g_en

        h_est = h + h_bias + d_hn * np.random.normal()
        vz_est = vz + d_vn * np.random.normal()
        vx_est = vx + d_vn * np.random.normal()
        vy_est = vy + d_vn * np.random.normal()

        # ---------------- controller (200 Hz) ----------------
        if step % CTRL_DIV == 0:
            dt_c = DT_PHYS * CTRL_DIV
            hg = h_est if use_imu_thrust else h
            vzg = vz_est if use_imu_thrust else vz
            vxg = vx_est if use_imu_thrust else vx
            vyg = vy_est if use_imu_thrust else vy
            vhg = math.sqrt(vxg * vxg + vyg * vyg)
            if hg < 0.0:
                hg = 0.0

            # ---- throttle command ----
            if engine_on:
                if panic:
                    target_k = K_MAX
                else:
                    target_k = k_from_plan(xi_est if use_imu_thrust else xi,
                                           k_param, xi_plan_start)
                if use_terminal and hg < H_TERM:
                    # closed-loop terminal descent, replacing the open-loop "cut to idle"
                    # that left the last metre uncontrolled. max() with the plan is what
                    # keeps it from ever throwing away deceleration the plan needs.
                    t_now = f_scale * thrust_ref(xi_est if use_imu_thrust else xi)
                    k_t = terminal_throttle(hg, vzg, mass, t_now)
                    if k_t > target_k:
                        target_k = k_t
                elif not use_terminal:
                    v_imp = math.sqrt(vhg * vhg + vzg * vzg + 2.0 * G * hg)
                    if v_imp < 1.75 or vzg >= 0.0:
                        target_k = K_MIN
                if vzg >= 0.0 and hg < 1.0:
                    target_k = K_MIN
            else:
                target_k = 0.6

            # ---- guidance: commanded thrust DIRECTION (shared with the planner) ----
            dx_err, dy_err = 0.0, 0.0
            if use_posctl and committed:
                dx_err = pos_x - x_touch_target
                dy_err = pos_y - y_touch_target
            if use_windtrim and engine_on:
                vx_int = clampf(vx_int + vxg * dt_c, -8.0, 8.0)
                vy_int = clampf(vy_int + vyg * dt_c, -8.0, 8.0)
                ax_bias = -KI_VX * vx_int
                ay_bias = -KI_VX * vy_int
            ucx, ucy, ucz, t_go = guidance_dir(hg, vxg, vyg, vzg, mass, CD_AXIAL,
                                               use_dragcomp, use_posctl and committed,
                                               dx_err, dy_err, ax_bias, ay_bias)
            if abs(vzg) <= 0.1:
                ucx, ucy, ucz = 0.0, 0.0, 1.0

            # Time-constant based filter (the original used a per-step constant, so its
            # bandwidth silently tracked dt). Filtering the DIRECTION VECTOR and
            # renormalising is the right generalisation of filtering an angle: it cannot
            # wrap, and it stays a valid direction for any pair of endpoints.
            a_f = dt_c / (0.030 + dt_c)
            upx, upy, upz = ucfx, ucfy, ucfz
            ucfx += (ucx - ucfx) * a_f
            ucfy += (ucy - ucfy) * a_f
            ucfz += (ucz - ucfz) * a_f
            uc_n = math.sqrt(ucfx * ucfx + ucfy * ucfy + ucfz * ucfz)
            if uc_n < 1e-9:
                ucfx, ucfy, ucfz = 0.0, 0.0, 1.0
            else:
                ucfx, ucfy, ucfz = ucfx / uc_n, ucfy / uc_n, ucfz / uc_n
            # The command's angular rate is the rotation that carries the previous
            # direction onto the current one: u_prev x u_now, over dt.
            # A raw second difference of that at 200 Hz is pure noise amplification, so
            # both the rate and the acceleration feedforwards are low-passed and clamped.
            omrx = (upy * ucfz - upz * ucfy) / dt_c
            omry = (upz * ucfx - upx * ucfz) / dt_c
            omrz = (upx * ucfy - upy * ucfx) / dt_c
            a_ff = dt_c / (0.080 + dt_c)
            opx, opy, opz = offx, offy, offz
            offx += (omrx - offx) * a_ff
            offy += (omry - offy) * a_ff
            offz += (omrz - offz) * a_ff
            ffm = math.sqrt(offx * offx + offy * offy + offz * offz)
            sc_ff = 3.0 / ffm if ffm > 3.0 else 1.0
            afx += ((offx - opx) / dt_c - afx) * a_ff
            afy += ((offy - opy) / dt_c - afy) * a_ff
            afz += ((offz - opz) / dt_c - afz) * a_ff
            afm = math.sqrt(afx * afx + afy * afy + afz * afz)
            sc_af = 20.0 / afm if afm > 20.0 else 1.0

            # ---- aero estimate (true relative wind, ESTIMATED attitude) ----
            rvx, rvy, rvz = vx - wind_x, vy - wind_y, vz
            v2 = rvx * rvx + rvy * rvy + rvz * rvz
            q = 0.5 * RHO * v2
            # a_hat = -v_rel, the direction the nose should point to fly at zero
            # incidence. cos(aoa) = a_hat . b, and (a_hat - cos(aoa) b) is the normal
            # direction scaled by sin(aoa) -- so the aero model needs no trig at all.
            ahx, ahy, ahz = 0.0, 0.0, 1.0
            cos_ae = 1.0
            if v2 > 1.0:
                vr = math.sqrt(v2)
                ahx, ahy, ahz = -rvx / vr, -rvy / vr, -rvz / vr
                cos_ae = ahx * bex + ahy * bey + ahz * bez

            # ---- thrust estimate the controller is allowed to use ----
            if use_imu_thrust:
                # MODEL first, IMU as a slow trim. A pure accelerometer estimate is
                # useless for the first ~50 ms of the burn: a_axial_f is still tracking
                # freefall drag (~13 N), so dividing the inverted command by it inflated
                # the loop gain ~16x, saturated the servo and threw the vehicle into a
                # 115 deg/s tumble. The nominal curve plus the commanded throttle is
                # known exactly on board; only the SCALE needs learning.
                t_model = act_k * thrust_ref(xi_est)
                t_imu = mass * a_axial_f - q * AREA * CD_AXIAL * cos_ae
                if t_model > 40.0 and t_imu > 20.0:
                    flev_est += (t_imu / t_model - flev_est) * 0.05
                    flev_est = clampf(flev_est, 0.80, 1.20)
                t_est_thrust = flev_est * t_model
            else:
                t_est_thrust = f_scale * act_k * thrust_ref(xi)   # truth (the original's cheat)
            # floor the inversion denominator: a bad estimate must not be able to blow the
            # loop gain up by orders of magnitude
            t_for_inv = t_est_thrust if t_est_thrust > 25.0 else 25.0

            # ---- attitude error as a ROTATION VECTOR ----
            # e = b x u_cmd points along the rotation axis that closes the error and has
            # magnitude sin(error). Rescaling to the angle gives the exact vector
            # generalisation of the planar theta_err -- with no wrapping, no gimbal lock,
            # and, because e is perpendicular to b by construction, no commanded roll.
            eex = bey * ucfz - bez * ucfy
            eey = bez * ucfx - bex * ucfz
            eez = bex * ucfy - bey * ucfx
            e_sin = math.sqrt(eex * eex + eey * eey + eez * eez)
            e_cos = bex * ucfx + bey * ucfy + bez * ucfz
            if e_sin > 1e-9:
                e_ang = math.asin(e_sin if e_sin < 1.0 else 1.0)
                if e_cos < 0.0:
                    e_ang = math.pi - e_ang
                e_sc = e_ang / e_sin
                eex, eey, eez = eex * e_sc, eey * e_sc, eez * e_sc

            # gimbal axes as the CONTROLLER sees them (from the estimate, not the
            # truth), and now from the estimated BODY frame rather than from world x --
            # they rotate with the airframe
            c1x, c1y, c1z, c2x, c2y, c2z = gimbal_basis(bex, bey, bez, gex, gey, gez)

            # Split the measured rate into roll and transverse. The gimbal produces no
            # torque about b, so feeding a roll rate into the rate loop would ask for
            # something impossible and the inversion would answer with a deflection that
            # does something else instead.
            w_roll = gyx * bex + gyy * bey + gyz * bez
            gtx = gyx - w_roll * bex
            gty = gyy - w_roll * bey
            gtz = gyz - w_roll * bez

            I_pitch = mass * (L_BODY * L_BODY / 12.0 + _CG_OFFSET * _CG_OFFSET)
            # aero cancellation from the ESTIMATED state, same arm as the plant.
            # tau = L_CP * (b x F_normal), and F_normal = qA*CNA*(a_hat - cos*b), so the
            # whole feedforward is one cross product.
            ffk = q * AREA * C_N_ALPHA * L_CP * ff_arm_scale
            tafx = ffk * (bey * ahz - bez * ahy)
            tafy = ffk * (bez * ahx - bex * ahz)
            tafz = ffk * (bex * ahy - bey * ahx)
            inv = 1.0 / (t_for_inv * L_GIMBAL)

            if use_cascade:
                # ---- outer attitude P -> rate command; inner rate P -> ang. accel ----
                k_rate = 2.0 * zeta * omega_n
                k_th = omega_n / (2.0 * zeta)
                eix += eex * dt_c
                eiy += eey * dt_c
                eiz += eez * dt_c
                ei_m = math.sqrt(eix * eix + eiy * eiy + eiz * eiz)
                if ei_m > 0.25:
                    ei_s = 0.25 / ei_m
                    eix, eiy, eiz = eix * ei_s, eiy * ei_s, eiz * ei_s
                ocx = k_th * eex + ki_att * eix
                ocy = k_th * eey + ki_att * eiy
                ocz = k_th * eez + ki_att * eiz
                if use_cmdff:
                    ocx += offx * sc_ff
                    ocy += offy * sc_ff
                    ocz += offz * sc_ff
                arx = k_rate * (ocx - gtx)
                ary = k_rate * (ocy - gty)
                arz = k_rate * (ocz - gtz)
                if use_cmdff:
                    arx += afx * sc_af
                    ary += afy * sc_af
                    arz += afz * sc_af
                trx = I_pitch * arx - tafx
                trqy = I_pitch * ary - tafy
                trqz = I_pitch * arz - tafz
                # ---- gyroscopic decoupling ----
                # A spinning airframe turns a demand on one gimbal channel into a
                # response on the other. For an axisymmetric body Euler's equations give
                #     I_t * dw_t/dt = tau_t - (I_t - I_a) * w_roll * (b x w_t)
                # so the cross-axis term is known exactly from quantities already in
                # hand, and cancelling it costs one cross product.
                #
                # Keep it in proportion. This is a cross-axis rate feedback of gain
                # ~1.5 rad/s at 90 deg/s against a 9 rad/s loop bandwidth, and the
                # precession torque is ~2 % of what the gimbal can produce. Measured
                # with OPT_NOGYRO the term is worth +0.45 points overall and ~+1.0
                # between 45 and 75 deg/s: cheap, correctly signed, and not a rescue.
                gyk = 0.0 if no_gyroff else (I_pitch - mass * I_AXIAL_COEF) * w_roll
                trx += gyk * (bey * gtz - bez * gty)
                trqy += gyk * (bez * gtx - bex * gtz)
                trqz += gyk * (bex * gty - bey * gtx)
                # Dynamic inversion, in vector form. The gimbal produces
                #   tau = -L * T * (b x s),   s = the nozzle deflection, perpendicular to b
                # and since s is perpendicular to b that inverts EXACTLY to
                #   s = (b x tau) / (L * T).
                # In the plane this is sin(delta) = -tau/(T*L), the scalar law, so nothing
                # about the tuning changes when the second axis is added.
                sqx = (bey * trqz - bez * trqy) * inv
                sqy = (bez * trx - bex * trqz) * inv
                sqz = (bex * trqy - bey * trx) * inv
                sd1 = clampf(sqx * c1x + sqy * c1y + sqz * c1z, -0.999, 0.999)
                sd2 = clampf(sqx * c2x + sqy * c2y + sqz * c2z, -0.999, 0.999)
                servo1 = math.degrees(math.asin(sd1)) * TVC_RATIO
                servo2 = math.degrees(math.asin(sd2)) * TVC_RATIO
            else:
                # ---- original single-loop PID, now on the error VECTOR ----
                if use_gyro_d:
                    dtx = kd * (offx * sc_ff - gtx)
                    dty = kd * (offy * sc_ff - gty)
                    dtz = kd * (offz * sc_ff - gtz)
                else:
                    dtx = kd * (eex - pex) / dt_c
                    dty = kd * (eey - pey) / dt_c
                    dtz = kd * (eez - pez) / dt_c
                pex, pey, pez = eex, eey, eez
                ii = ki if engine_on else 0.0
                pidx = kp * eex + ii * (eix + eex * dt_c) + dtx
                pidy = kp * eey + ii * (eiy + eey * dt_c) + dty
                pidz = kp * eez + ii * (eiz + eez * dt_c) + dtz
                # A demand about the +y axis deflects the nozzle along -u1, which is the
                # same 90-degree rotation the dynamic inversion applies: s ~ b x demand.
                # That is where the planar law's leading minus sign comes from.
                rwx = bey * pidz - bez * pidy
                rwy = bez * pidx - bex * pidz
                rwz = bex * pidy - bey * pidx
                raw1 = (rwx * c1x + rwy * c1y + rwz * c1z) * TVC_SERVO_MAX
                raw2 = (rwx * c2x + rwy * c2y + rwz * c2z) * TVC_SERVO_MAX

                ff1, ff2 = 0.0, 0.0
                if v2 > 1.0 and t_est_thrust > 1.0 and engine_on:
                    fvx = -(bey * tafz - bez * tafy) * inv
                    fvy = -(bez * tafx - bex * tafz) * inv
                    fvz = -(bex * tafy - bey * tafx) * inv
                    r1 = clampf(fvx * c1x + fvy * c1y + fvz * c1z, -0.0872, 0.0872)
                    r2 = clampf(fvx * c2x + fvy * c2y + fvz * c2z, -0.0872, 0.0872)
                    ff1 = math.degrees(math.asin(r1)) * TVC_RATIO
                    ff2 = math.degrees(math.asin(r2)) * TVC_RATIO

                servo1 = raw1 + ff1
                servo2 = raw2 + ff2
                if use_dyninv:
                    dyn_s = T_REF / t_for_inv
                    servo1 *= dyn_s
                    servo2 *= dyn_s

                # conditional integration (anti-windup), per gimbal axis. q1/q2 are the
                # error components that drive each servo positive, so the original's
                # "keep integrating only while the error still pushes that way" rule
                # carries over unchanged.
                q1 = rwx * c1x + rwy * c1y + rwz * c1z
                q2 = rwx * c2x + rwy * c2y + rwz * c2z
                ok1 = engine_on and (q1 > 0.0 if servo1 > TVC_SERVO_MAX
                                     else (q1 < 0.0 if servo1 < -TVC_SERVO_MAX else True))
                ok2 = engine_on and (q2 > 0.0 if servo2 > TVC_SERVO_MAX
                                     else (q2 < 0.0 if servo2 < -TVC_SERVO_MAX else True))
                d_e1 = (eex * c1x + eey * c1y + eez * c1z) * dt_c
                d_e2 = (eex * c2x + eey * c2y + eez * c2z) * dt_c
                # servo 1 is driven by the u2 error component and vice versa, so the
                # gate for one axis applies to the other's integral component
                if not ok1:
                    d_e2 = 0.0
                if not ok2:
                    d_e1 = 0.0
                eix += d_e1 * c1x + d_e2 * c2x
                eiy += d_e1 * c1y + d_e2 * c2y
                eiz += d_e1 * c1z + d_e2 * c2z

            if not engine_on:
                servo1, servo2 = 0.0, 0.0
            servo1 = clampf(servo1, -TVC_SERVO_MAX, TVC_SERVO_MAX)
            servo2 = clampf(servo2, -TVC_SERVO_MAX, TVC_SERVO_MAX)
            target_tvc1 = round(servo1 / SERVO_QUANT) * SERVO_QUANT
            target_tvc2 = round(servo2 / SERVO_QUANT) * SERVO_QUANT

        # ---------------- throttle actuator ----------------
        e_k = target_k - act_k
        if abs(e_k) < 0.001:
            act_k, k_vel = target_k, 0.0
        else:
            d_k = 1.0 if e_k > 0.0 else -1.0
            v_safe = math.sqrt(2.0 * THROTTLE_ACCEL * abs(e_k))
            v_t = d_k * min(THROTTLE_SPEED, v_safe)
            dv = v_t - k_vel
            dv_max = THROTTLE_ACCEL * DT_PHYS
            k_vel += clampf(dv, -dv_max, dv_max)
            act_k += k_vel * DT_PHYS
            if (e_k > 0.0 and act_k > target_k) or (e_k < 0.0 and act_k < target_k):
                act_k, k_vel = target_k, 0.0
        act_k = clampf(act_k, K_MIN, K_MAX)

        # ---------------- servo actuators (one per gimbal axis) ----------------
        # Two independent servos, so the travel envelope is a SQUARE, not a cone: each
        # axis has its own limit, which is what a two-servo gimbal ring actually gives.
        e_s = target_tvc1 - tvc1_pos
        if abs(e_s) < 0.01:
            tvc1_pos, tvc1_vel = target_tvc1, 0.0
        else:
            d_s = 1.0 if e_s > 0.0 else -1.0
            v_t = d_s * min(TVC_MAX_SPEED, math.sqrt(2.0 * TVC_MAX_ACCEL * abs(e_s)))
            dv_max = TVC_MAX_ACCEL * DT_PHYS
            tvc1_vel += clampf(v_t - tvc1_vel, -dv_max, dv_max)
            tvc1_pos += tvc1_vel * DT_PHYS
            if (e_s > 0.0 and tvc1_pos > target_tvc1) or (e_s < 0.0 and tvc1_pos < target_tvc1):
                tvc1_pos, tvc1_vel = target_tvc1, 0.0
        tvc1_pos = clampf(tvc1_pos, -TVC_SERVO_MAX, TVC_SERVO_MAX)

        e_s = target_tvc2 - tvc2_pos
        if abs(e_s) < 0.01:
            tvc2_pos, tvc2_vel = target_tvc2, 0.0
        else:
            d_s = 1.0 if e_s > 0.0 else -1.0
            v_t = d_s * min(TVC_MAX_SPEED, math.sqrt(2.0 * TVC_MAX_ACCEL * abs(e_s)))
            dv_max = TVC_MAX_ACCEL * DT_PHYS
            tvc2_vel += clampf(v_t - tvc2_vel, -dv_max, dv_max)
            tvc2_pos += tvc2_vel * DT_PHYS
            if (e_s > 0.0 and tvc2_pos > target_tvc2) or (e_s < 0.0 and tvc2_pos < target_tvc2):
                tvc2_pos, tvc2_vel = target_tvc2, 0.0
        tvc2_pos = clampf(tvc2_pos, -TVC_SERVO_MAX, TVC_SERVO_MAX)

        # ---------------- motor ----------------
        raw_thrust = 0.0
        thrust = 0.0
        if engine_on and xi < 1.0:
            # f_scale is the per-flight grain scatter, (1 + thr_dev) the moment-to-
            # moment wander the stand measured. Neither is known to the planner.
            raw_thrust = f_scale * (1.0 + thr_dev) * thrust_ref(xi)
            if raw_thrust < 0.0:
                raw_thrust = 0.0
            thrust = act_k * raw_thrust
        elif engine_on and xi >= 1.0:
            prop_out = True

        # ---------------- forces and moments (all vectors) ----------------
        # True gimbal axes. The controller worked in its own estimate of this frame;
        # the nozzle actually deflects in this one.
        p1x, p1y, p1z, p2x, p2y, p2z = gimbal_basis(bx, by, bz, gx, gy, gz)
        d1 = math.radians(tvc1_pos / TVC_RATIO) + noz_b1
        d2 = math.radians(tvc2_pos / TVC_RATIO) + noz_b2
        sd1, sd2 = math.sin(d1), math.sin(d2)
        s_m2 = sd1 * sd1 + sd2 * sd2
        if s_m2 > 0.999:                       # cannot deflect past the body-normal plane
            s_sc = math.sqrt(0.999 / s_m2)
            sd1, sd2, s_m2 = sd1 * s_sc, sd2 * s_sc, 0.999
        # nozzle deflection vector (perpendicular to b) and the resulting thrust axis
        sx = sd1 * p1x + sd2 * p2x
        sy = sd1 * p1y + sd2 * p2y
        sz = sd1 * p1z + sd2 * p2z
        c_noz = math.sqrt(1.0 - s_m2)
        tdx, tdy, tdz = c_noz * bx + sx, c_noz * by + sy, c_noz * bz + sz

        rvx, rvy, rvz = vx - wind_x, vy - wind_y, vz
        v2 = rvx * rvx + rvy * rvy + rvz * rvz
        v_rel = math.sqrt(v2)
        q = 0.5 * RHO * v2

        f_ax = f_ay = f_az = 0.0
        tax = tay = taz = 0.0
        if v_rel > 0.05:
            ahx, ahy, ahz = -rvx / v_rel, -rvy / v_rel, -rvz / v_rel
            ca = ahx * bx + ahy * by + ahz * bz          # cos(angle of attack)
            # ONE normal force feeding BOTH the moment and the translational balance.
            # (a_hat - cos*b) is the normal direction scaled by sin(aoa) exactly, so the
            # whole aero model needs no trigonometry -- and, unlike an atan2 formulation,
            # it has no azimuth to go singular when the vehicle is exactly aligned.
            f_axial = q * AREA * cd * ca
            fnk = q * AREA * C_N_ALPHA
            f_ax = f_axial * bx + fnk * (ahx - ca * bx)
            f_ay = f_axial * by + fnk * (ahy - ca * by)
            f_az = f_axial * bz + fnk * (ahz - ca * bz)
            # moment = L_CP * (b x F_normal); the axial part contributes nothing.
            # physically scaled damping (was a magic 0.1*|v|*I, ~10x too large)
            # Damping acts on the TRANSVERSE rate only. It comes from the fins seeing a
            # local angle of attack as the body pitches; rolling about the long axis
            # presents them with none, so an uncanted airframe has almost no aero roll
            # damping. Applying the transverse coefficient to the roll axis would quietly
            # brake the spin and flatter the controller.
            c_damp = 0.5 * RHO * v_rel * AREA * C_N_ALPHA * L_CP * L_CP
            wr_t = wx * bx + wy * by + wz * bz
            tax = L_CP * fnk * (by * ahz - bz * ahy) - c_damp * (wx - wr_t * bx)
            tay = L_CP * fnk * (bz * ahx - bx * ahz) - c_damp * (wy - wr_t * by)
            taz = L_CP * fnk * (bx * ahy - by * ahx) - c_damp * (wz - wr_t * bz)

        f_tx, f_ty, f_tz = thrust * tdx, thrust * tdy, thrust * tdz
        # gimbal moment = (-L*b) x F = -L*T*(b x s): perpendicular to b, so it cannot
        # induce roll no matter how the two axes are commanded
        ttx = -L_GIMBAL * thrust * (by * sz - bz * sy)
        tty = -L_GIMBAL * thrust * (bz * sx - bx * sz)
        ttz = -L_GIMBAL * thrust * (bx * sy - by * sx)

        I_pitch = mass * (L_BODY * L_BODY / 12.0 + _CG_OFFSET * _CG_OFFSET)
        I_axial = mass * I_AXIAL_COEF
        ax = (f_tx + f_ax) / mass
        ay = (f_ty + f_ay) / mass
        az = (f_tz + f_az) / mass - G

        # ---- rotational dynamics, now with a roll degree of freedom ----
        # Euler for an axisymmetric body, I*dw/dt + w x (I w) = tau. Splitting w into a
        # roll part w_r*b and a transverse part w_t, the cross term collapses to
        #     w x (I w) = (I_t - I_a) * w_r * (b x w_t)
        # so the whole gyroscopic effect is one cross product. It is a real torque, not a
        # modelling artefact: it is why a spinning body precesses instead of responding
        # in the plane it was pushed in.
        #
        # No modelled torque has a component along b, so the roll rate is constant. Both
        # facts are checked in tools/verify_3d.py.
        w_r = wx * bx + wy * by + wz * bz
        wtx, wty, wtz = wx - w_r * bx, wy - w_r * by, wz - w_r * bz
        gyk = (I_pitch - I_axial) * w_r
        tot_x = ttx + tax - gyk * (by * wtz - bz * wty)
        tot_y = tty + tay - gyk * (bz * wtx - bx * wtz)
        tot_z = ttz + taz - gyk * (bx * wty - by * wtx)
        # transverse components accelerate against I_t, the roll component against I_a
        tr_r = tot_x * bx + tot_y * by + tot_z * bz
        alx = (tot_x - tr_r * bx) / I_pitch + tr_r * bx / I_axial
        aly = (tot_y - tr_r * by) / I_pitch + tr_r * by / I_axial
        alz = (tot_z - tr_r * bz) / I_pitch + tr_r * bz / I_axial

        # body-axial specific force, as an accelerometer strapped to the axis would see it
        a_axial_true = ((f_tx + f_ax) * bx + (f_ty + f_ay) * by + (f_tz + f_az) * bz)
        a_axial_meas = a_axial_true / mass + d_an * np.random.normal()
        a_axial_f += (a_axial_meas - a_axial_f) * 0.02

        # ---------------- delta-V bookkeeping ----------------
        if engine_on:
            dv_raw += raw_thrust / mass * DT_PHYS
            dv_clamp += (raw_thrust - thrust) / mass * DT_PHYS
            # steering cost: the vertical component the tilt gives away, in ANY azimuth
            dv_tilt += thrust * (1.0 - tdz) / mass * DT_PHYS
            dv_grav += G * DT_PHYS
            if xi >= 1.0:
                dv_coast += G * DT_PHYS
            dv_aero += f_az / mass * DT_PHYS

        # ---------------- integrate ----------------
        nh = h + vz * DT_PHYS
        touchdown = nh <= 0.0
        # sub-step to the ground plane: `frac` is a TIME here, so it must NOT be
        # multiplied by dt again (the original did, making the correction 1000x small)
        dt_s = DT_PHYS
        if touchdown:
            dt_s = h / (-vz) if vz < -1e-9 else 0.0
            if dt_s > DT_PHYS:
                dt_s = DT_PHYS

        vx += ax * dt_s
        vy += ay * dt_s
        vz += az * dt_s
        wx += alx * dt_s
        wy += aly * dt_s
        wz += alz * dt_s
        pos_x += vx * dt_s
        pos_y += vy * dt_s
        # Both body axes advance by the rotation w carries them through: db/dt = w x b
        # and dg/dt = w x g. The roll rate is no longer projected out of w -- it is a
        # real degree of freedom now, and g is what tracks where it has taken the
        # airframe.
        nbx = bx + (wy * bz - wz * by) * dt_s
        nby = by + (wz * bx - wx * bz) * dt_s
        nbz = bz + (wx * by - wy * bx) * dt_s
        ngx = gx + (wy * gz - wz * gy) * dt_s
        ngy = gy + (wz * gx - wx * gz) * dt_s
        ngz = gz + (wx * gy - wy * gx) * dt_s
        b_n = math.sqrt(nbx * nbx + nby * nby + nbz * nbz)
        bx, by, bz = nbx / b_n, nby / b_n, nbz / b_n
        # Re-orthogonalise g against b and renormalise. Integrating two unit vectors
        # independently lets the frame shear; a Gram-Schmidt step each tick keeps it a
        # frame, which is the discrete stand-in for the constraints the continuous
        # rotation preserves for free.
        gd = ngx * bx + ngy * by + ngz * bz
        ngx -= gd * bx
        ngy -= gd * by
        ngz -= gd * bz
        g_n = math.sqrt(ngx * ngx + ngy * ngy + ngz * ngz)
        if g_n > 1e-9:
            gx, gy, gz = ngx / g_n, ngy / g_n, ngz / g_n

        if touchdown:
            h = 0.0
            break
        h = nh
        if h < min_h:
            min_h = h
        if engine_on and xi < 1.0:
            # burn progress advances on the grain clock, independent of the clamp
            xi += tau_rate * DT_PHYS
            if xi > 1.0:
                xi = 1.0
            mass -= raw_thrust * MASS_PER_IMPULSE * DT_PHYS
            if mass < m_dry:
                mass = m_dry
            # on board, burn progress is just a timer: the only thing the flight computer
            # needs is elapsed burn time over its best estimate of the burn duration
            xi_est += (1.0 / NOMINAL_BURN_T) * DT_PHYS if use_imu_thrust else tau_rate * DT_PHYS
            if xi_est > 1.0:
                xi_est = 1.0

        if engine_on and vz >= 0.0 and h > GATE_H:
            # ascending again above the pad: a stall, NOT a landing. Keep flying so the
            # outcome is scored honestly instead of exiting here as the original did.
            pass

        if record and step % 40 == 0 and n_tel < telem.shape[0]:
            telem[n_tel, 0] = t_total
            telem[n_tel, 1] = h
            telem[n_tel, 2] = vx
            telem[n_tel, 3] = vy
            telem[n_tel, 4] = vz
            telem[n_tel, 5] = math.degrees(math.acos(clampf(bz, -1.0, 1.0)))
            telem[n_tel, 6] = math.degrees(math.acos(clampf(ucfz, -1.0, 1.0)))
            telem[n_tel, 7] = tvc1_pos
            telem[n_tel, 8] = tvc2_pos
            telem[n_tel, 9] = act_k
            telem[n_tel, 10] = thrust
            telem[n_tel, 11] = math.degrees(math.sqrt(wx * wx + wy * wy + wz * wz))
            telem[n_tel, 12] = pos_x
            telem[n_tel, 13] = pos_y
            telem[n_tel, 14] = xi
            telem[n_tel, 15] = math.degrees(math.atan2(by, bx))
            telem[n_tel, 16] = math.degrees(wx * bx + wy * by + wz * bz)   # roll rate
            n_tel += 1

        t_total += DT_PHYS
        if engine_on:
            t_burn += DT_PHYS
        step += 1

    landed = h <= GATE_H
    # Attitude is reported as the TOTAL tilt from vertical and the total angular rate,
    # so the landing gates mean the same thing they did in the plane: how far from
    # upright, and how fast it is turning -- in any azimuth, not just one.
    tilt_deg = math.degrees(math.acos(clampf(bz, -1.0, 1.0)))
    # The rate gate scores the TRANSVERSE rate. Roll is an uncontrolled inherited spin,
    # not an attitude-control failure, and there is no actuator for it until the fins
    # arrive -- scoring it would grade the vehicle on something the guidance cannot
    # affect. It is reported separately so it is still visible.
    w_r_f = wx * bx + wy * by + wz * bz
    wtxf, wtyf, wtzf = wx - w_r_f * bx, wy - w_r_f * by, wz - w_r_f * bz
    om_deg = math.degrees(math.sqrt(wtxf * wtxf + wtyf * wtyf + wtzf * wtzf))
    roll_deg = math.degrees(w_r_f)
    return (h, vx, vy, vz, tilt_deg, om_deg, pos_x, pos_y,
            h_ign_actual, h_cmd, xi, 1.0 if prop_out else 0.0,
            1.0 if landed else 0.0, n_tel,
            dv_raw, dv_clamp, dv_tilt, dv_grav, dv_aero, vz_ign, dv_coast, roll_deg)


# ======================================================================
# --- MONTE CARLO WITH COMMON RANDOM NUMBERS ---------------------------
# Every stage sees the SAME (vx0, vz0, seed) list, so stage-to-stage differences are
# real algorithm differences, not RNG luck. The original drew fresh noise inside the
# prange loop for every candidate, which is why its grid search was mostly ranking noise.
# ======================================================================
@njit(parallel=True, cache=True)
def run_mc(stage, vx_arr, vz_arr, seeds, kp, ki, kd, omega_n, zeta, ki_att, opts,
           ff_arm_scale, honest, profile, out, wn_slope=0.0):
    """Fly the scenario list. `wn_slope` schedules the attitude bandwidth on entry speed:

        omega_n(|vz0|) = omega_n + wn_slope * (|vz0| - WN_REF_VZ)

    The entry state is known before the burn, so this is a PRE-FLIGHT lookup, not in-flight
    adaptation: exactly what tools/precalibrate.py fits and writes to flash.
    """
    n = seeds.shape[0]
    dummy = np.zeros((1, N_TELEM), dtype=np.float64)
    for i in prange(n):
        wn_i = omega_n + wn_slope * (abs(vz_arr[i]) - WN_REF_VZ)
        if wn_i < WN_MIN:
            wn_i = WN_MIN
        if wn_i > WN_MAX:
            wn_i = WN_MAX
        (h, vx, vy, vz, th, om, px, py, h_ign, h_cmd, xi, pout, landed, _,
         dv_raw, dv_clamp, dv_tilt, dv_grav, dv_aero, vz_ign, dv_coast, roll) = fly(
            stage, seeds[i], vx_arr[i], vz_arr[i], kp, ki, kd,
            wn_i, zeta, ki_att, opts, ff_arm_scale, honest, profile, False, dummy)
        out[i, 0] = h
        # column 1 is the horizontal SPEED, so the |vx| gate keeps its meaning in 3-D:
        # it is now a limit on drift in any direction rather than along one axis
        out[i, 1] = math.sqrt(vx * vx + vy * vy)
        out[i, 2] = vz
        out[i, 3] = th
        out[i, 4] = om
        out[i, 5] = math.sqrt(px * px + py * py)
        out[i, 6] = h_ign
        out[i, 7] = h_cmd
        out[i, 8] = xi
        out[i, 9] = pout
        out[i, 10] = landed
        out[i, 11] = dv_raw
        out[i, 12] = dv_clamp
        out[i, 13] = dv_tilt
        out[i, 14] = dv_grav
        out[i, 15] = dv_aero
        out[i, 16] = vz_ign
        out[i, 17] = dv_coast
        out[i, 18] = vx
        out[i, 19] = vy
        out[i, 20] = roll


def score(out):
    """Score a batch of flights.

    In 3-D the horizontal gate is on the SPEED, the attitude gate on the total tilt
    from vertical and the rate gate on the magnitude of the angular velocity. Each is
    the rotationally symmetric reading of the planar gate, so a vehicle that drifts
    0.6 m/s along each of two axes now fails a 0.75 m/s gate it would have passed
    one axis at a time. That makes the 3-D numbers slightly harsher than the planar
    ones by construction, which is the honest comparison.
    """
    h, vh, vz, th, om = out[:, 0], out[:, 1], out[:, 2], out[:, 3], out[:, 4]
    landed = out[:, 10] > 0.5
    g_vz = np.abs(vz) < GATE_VZ
    g_vh = vh < GATE_VH
    g_th = th < GATE_TH
    g_om = om < GATE_OMEGA
    orig = g_vz & g_vh & g_th                       # the original three gates
    strict = orig & g_om & landed                   # + not tumbling + actually landed
    pen = ((np.abs(vz) / GATE_VZ) ** 2 + (vh / GATE_VH) ** 2
           + (th / GATE_TH) ** 2 + (om / GATE_OMEGA) ** 2
           + np.where(landed, 0.0, 25.0))
    return {
        'orig': orig.mean() * 100, 'strict': strict.mean() * 100,
        'vz': g_vz.mean() * 100, 'vh': g_vh.mean() * 100,
        'th': g_th.mean() * 100, 'om': g_om.mean() * 100,
        'landed': landed.mean() * 100,
        'pen': pen.mean(), 'pen_med': np.median(pen),
        'p95_vz': np.percentile(np.abs(vz), 95),
        'p95_vh': np.percentile(vh, 95),
        'p95_th': np.percentile(th, 95),
        'prop_out': (out[:, 9] > 0.5).mean() * 100,
    }


def wilson(k, n):
    if n == 0:
        return 0.0, 0.0
    p = k / n
    z = 1.96
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    hw = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, (c - hw) * 100), min(1.0, (c + hw) * 100)


def build_scenarios(n_per_state, seed0=20260729):
    """Grid of entry states.

    `vx_states` is the horizontal SPEED at H_START; its azimuth is drawn per flight
    inside fly(), from that flight's seed, so every stage sees the identical set of
    3-D entry geometries and the common-random-numbers comparison still holds.
    """
    vx_states = np.arange(0.0, 16.0, 3.0)
    # entry envelope: 20 to 55 m/s down, in 5 m/s steps (8 states)
    vz_states = np.arange(-20.0, -56.0, -5.0)
    vx_l, vz_l, sd = [], [], []
    s = seed0
    for a in vx_states:
        for b in vz_states:
            for _ in range(n_per_state):
                vx_l.append(a)
                vz_l.append(b)
                sd.append(s)
                s += 1
    return (np.array(vx_l), np.array(vz_l), np.array(sd, dtype=np.int64),
            vx_states, vz_states)


STAGE_NAMES = [
    "0 baseline      PID(theta)->servo, ZEV gain 1, energy cutoff",
    "1 +thrust norm  command scaled by 1/T_est (kills the 10-230x gain sweep)",
    "2 +cascade      attitude-P / gyro rate-P from (omega_n, zeta)",
    "3 +planner      correct ignition pad + Illinois solve, drag-credited tilt",
]
N_STAGES = len(STAGE_NAMES)

OPT_CMDFF, OPT_TERMINAL, OPT_MARGIN, OPT_POSCTL, OPT_WINDTRIM = 1, 2, 4, 8, 16
OPT_GYROD = 32
OPT_ALTIGN = 64
OPT_NOGYRO = 128
OPT_IGNPAD_HIGH = 256


def tune_cascade(vx_a, vz_a, seeds, kp, ki, kd, profile):
    """Re-tune (omega_n, zeta, ki_att) under COMMON RANDOM NUMBERS.

    Every candidate flies the identical scenario list, so the ranking is a real ranking
    rather than an RNG lottery -- which is the defect that makes the original's
    coarse-to-fine grid search unreliable (+/-5.5 % sampling noise at 162 flights per
    candidate, far larger than the gap between good candidates). The objective is the
    smooth mean penalty, not the step-function success count, so the search has usable
    gradient information.
    """
    best = None
    out = np.zeros((seeds.shape[0], N_OUT))
    print("  omega_n  zeta  ki_att |  strict%   penalty")
    for wn in (6.0, 9.0, 12.0, 16.0, 22.0):
        for z in (0.7, 1.0, 1.4):
            for kia in (0.0, 1.5, 3.0):
                run_mc(N_STAGES - 1, vx_a, vz_a, seeds, kp, ki, kd, wn, z, kia,
                       0, 1.0, False, profile, out)
                sc = score(out)
                if best is None or sc['pen'] < best[0]:
                    best = (sc['pen'], wn, z, kia)
    print(f"  -> best: omega_n={best[1]}, zeta={best[2]}, ki_att={best[3]} "
          f"(penalty {best[0]:.4f})")
    return best[1], best[2], best[3]


def report(tag, vx_a, vz_a, seeds, kp, ki, kd, omega_n, zeta, ki_att, profile):
    """Run the whole ladder under one dispersion profile and print the table."""
    n = len(seeds)
    out = np.zeros((n, N_OUT))
    print(f"\n{'='*100}")
    print(f"DISPERSION PROFILE {profile}: {PROFILE_NAMES[profile]}")
    print(f"{'='*100}")
    print(f"{'stage':<62} {'strict%':>8} {'95% CI':>14} {'pen':>9}")
    print("-" * 100)
    res = []
    for st in range(N_STAGES):
        run_mc(st, vx_a, vz_a, seeds, kp, ki, kd, omega_n, zeta, ki_att,
               0, 1.0, False, profile, out)
        sc = score(out)
        lo, hi = wilson(sc['strict'] / 100 * n, n)
        res.append((st, sc, out.copy()))
        print(f"{STAGE_NAMES[st]:<62} {sc['strict']:8.2f} "
              f"[{lo:5.1f},{hi:5.1f}] {sc['pen']:9.4f}")

    print(f"\n{'stage':<8} {'landed':>8} {'|vz|':>7} {'|v_h|':>7} {'|th|':>7} {'|om|':>7}"
          f" {'p95vz':>7} {'p95vh':>7} {'p95th':>7} {'dry%':>6}")
    for st, sc, _ in res:
        print(f"{st:<8} {sc['landed']:8.2f} {sc['vz']:7.2f} {sc['vh']:7.2f} {sc['th']:7.2f} "
              f"{sc['om']:7.2f} {sc['p95_vz']:7.2f} {sc['p95_vh']:7.3f} {sc['p95_th']:7.2f} "
              f"{sc['prop_out']:6.1f}")

    b, f = res[0][1], res[-1][1]
    print(f"\n  NET  strict {b['strict']:.2f} % -> {f['strict']:.2f} %"
          f"   ({f['strict']-b['strict']:+.2f} points)")
    print(f"       penalty {b['pen']:.4f} -> {f['pen']:.4f}"
          f"   ({(1-f['pen']/max(b['pen'],1e-12))*100:+.1f} %)")
    print(f"       p95 |vz| {b['p95_vz']:.2f} -> {f['p95_vz']:.2f} m/s,"
          f"  p95 |v_h| {b['p95_vh']:.3f} -> {f['p95_vh']:.3f} m/s,"
          f"  p95 |theta| {b['p95_th']:.2f} -> {f['p95_th']:.2f} deg")

    # ---- ideas that were measured and REJECTED, plus honesty checks ----
    # fair-baseline comparison: the original structure, but with D taken from the gyro
    print(f"\n  fair-baseline check (single-loop PID, D from the gyro not from d(error)/dt):")
    print(f"  {'variant':<58} {'strict%':>8} {'p95vz':>7} {'p95vh':>7} {'p95th':>7} {'pen':>9}")
    for st_fb in (0, 1):
        run_mc(st_fb, vx_a, vz_a, seeds, kp, ki, kd, omega_n, zeta, ki_att,
               OPT_GYROD, 1.0, False, profile, out)
        sc = score(out)
        print(f"  {'stage ' + str(st_fb) + ' + gyro-derived D':<58} {sc['strict']:8.2f} "
              f"{sc['p95_vz']:7.2f} {sc['p95_vh']:7.3f} {sc['p95_th']:7.2f} {sc['pen']:9.4f}")

    print(f"\n  measured separately (not rungs on the ladder):")
    print(f"  {'variant':<58} {'strict%':>8} {'p95vz':>7} {'p95th':>7} {'pen':>9} {'dry%':>6}")
    top = N_STAGES - 1
    variants = [
        ("REJECTED: + command rate/accel feedforward", OPT_CMDFF, 1.0, False),
        ("REJECTED: + constant-velocity terminal descent", OPT_TERMINAL, 1.0, False),
        ("REJECTED: + 0.35 m plan altitude margin", OPT_MARGIN, 1.0, False),
        ("REJECTED: + integral-of-vx wind trim", OPT_WINDTRIM, 1.0, False),
        ("CONDITIONAL: + ZEM/ZEV position control", OPT_POSCTL, 1.0, False),
        ("SENSITIVITY: aero FF arm wrong by 1.71x", 0, ARM_DISCREPANCY, False),
        ("HONEST: no motor truth, IMU thrust, noisy nav", 0, 1.0, True),
    ]
    for name, opt, arm, hon in variants:
        run_mc(top, vx_a, vz_a, seeds, kp, ki, kd, omega_n, zeta, ki_att,
               opt, arm, hon, profile, out)
        sc = score(out)
        print(f"  {name:<58} {sc['strict']:8.2f} {sc['p95_vz']:7.2f} {sc['p95_th']:7.2f} "
              f"{sc['pen']:9.4f} {sc['prop_out']:6.1f}")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--quick', action='store_true', help='small sample')
    ap.add_argument('--tune', action='store_true', help='re-tune the cascade gains under CRN')
    ap.add_argument('--runs', type=int, default=0, help='runs per initial state')
    ap.add_argument('--profile', type=int, default=-1,
                    help='0 = motor-only (as the original), 1 = full; default runs both')
    args = ap.parse_args()

    n_per = args.runs if args.runs > 0 else (8 if args.quick else 40)
    vx_a, vz_a, seeds, vx_states, vz_states = build_scenarios(n_per)
    n = len(seeds)

    kp, ki, kd = 2.10, 0.45, 1.05
    # retuned under common random numbers (tools: --tune). ki_att = 0: with dynamic
    # inversion the loop needs no integral trim, the rate loop already holds attitude.
    omega_n, zeta, ki_att = 9.0, 1.0, 0.0

    print("=" * 100)
    print("TVC LANDER v2 - STAGED ALGORITHM COMPARISON (common random numbers)")
    print("=" * 100)
    print(f"scenarios     : {n}  ({len(vx_states)} x {len(vz_states)} initial states "
          f"x {n_per} runs), identical for every stage")
    print(f"rates         : plant {1/DT_PHYS:.0f} Hz, controller "
          f"{1/(DT_PHYS*CTRL_DIV):.0f} Hz, planner {1/(DT_PHYS*PLAN_DIV):.0f} Hz")
    print(f"gates         : |vz|<{GATE_VZ} |v_h|<{GATE_VH} |tilt|<{GATE_TH} (original)"
          f"  PLUS |omega|<{GATE_OMEGA} deg/s and h<{GATE_H} m (strict)")
    print(f"ignition delay: U({IGN_DELAY_LO}, {IGN_DELAY_HI}) s in both profiles")

    print("\ncompiling...", flush=True)
    t0 = time.time()
    tmp = np.zeros((4, N_OUT))
    for st in (0, N_STAGES - 1):
        run_mc(st, vx_a[:4], vz_a[:4], seeds[:4], kp, ki, kd, omega_n, zeta, ki_att,
               15, 1.0, True, 1, tmp)
    print(f"  JIT done in {time.time()-t0:.1f} s")

    profiles = [0, 1] if args.profile < 0 else [args.profile]

    if args.tune:
        print(f"\n--- re-tuning cascade gains under CRN (profile {profiles[0]}) ---")
        sub = min(n, 1200)
        omega_n, zeta, ki_att = tune_cascade(vx_a[:sub], vz_a[:sub], seeds[:sub],
                                             kp, ki, kd, profiles[0])

    print(f"\ngains: PID (kp={kp}, ki={ki}, kd={kd}) for stages 0-1, "
          f"cascade (omega_n={omega_n}, zeta={zeta}, ki_att={ki_att}) for stages 2+")

    all_res = {}
    for prof in profiles:
        t0 = time.time()
        all_res[prof] = report("", vx_a, vz_a, seeds, kp, ki, kd,
                               omega_n, zeta, ki_att, prof)
        print(f"\n  (profile {prof} took {time.time()-t0:.1f} s)")

    # heat maps: baseline vs best, for each profile run
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        for prof, res in all_res.items():
            fig, axs = plt.subplots(1, 3, figsize=(19, 6))
            grids = []
            for gi, (st, sc, o) in enumerate((res[0], res[-1])):
                g = np.full((len(vz_states), len(vx_states)), np.nan)
                ok = ((np.abs(o[:, 2]) < GATE_VZ) & (o[:, 1] < GATE_VH)
                      & (o[:, 3] < GATE_TH) & (o[:, 4] < GATE_OMEGA)
                      & (o[:, 10] > 0.5))
                for i, bb in enumerate(vz_states):
                    for j, aa in enumerate(vx_states):
                        m = (vx_a == aa) & (vz_a == bb)
                        if m.sum():
                            g[i, j] = ok[m].mean() * 100
                grids.append(g)
                ax = axs[gi]
                im = ax.imshow(g, origin='lower', cmap='RdYlGn', vmin=0, vmax=100)
                ax.set_xticks(range(len(vx_states)))
                ax.set_yticks(range(len(vz_states)))
                ax.set_xticklabels([f"{v:.0f}" for v in vx_states])
                ax.set_yticklabels([f"{v:.0f}" for v in vz_states])
                ax.set_xlabel('initial horizontal speed (m/s)')
                ax.set_ylabel('initial Vz (m/s)')
                ax.set_title(f"stage {st}: {sc['strict']:.1f} % strict")
                for i in range(len(vz_states)):
                    for j in range(len(vx_states)):
                        ax.text(j, i, f"{g[i,j]:.0f}", ha='center', va='center',
                                color='black' if 25 < g[i, j] < 75 else 'white',
                                fontsize=8, fontweight='bold')
                plt.colorbar(im, ax=ax, label='%')
            d = grids[1] - grids[0]
            ax = axs[2]
            lim = max(1.0, float(np.nanmax(np.abs(d))))
            im = ax.imshow(d, origin='lower', cmap='PuOr', vmin=-lim, vmax=lim)
            ax.set_xticks(range(len(vx_states)))
            ax.set_yticks(range(len(vz_states)))
            ax.set_xticklabels([f"{v:.0f}" for v in vx_states])
            ax.set_yticklabels([f"{v:.0f}" for v in vz_states])
            ax.set_xlabel('initial horizontal speed (m/s)')
            ax.set_ylabel('initial Vz (m/s)')
            ax.set_title('improvement, points')
            for i in range(len(vz_states)):
                for j in range(len(vx_states)):
                    ax.text(j, i, f"{d[i,j]:+.0f}", ha='center', va='center',
                            fontsize=8, fontweight='bold')
            plt.colorbar(im, ax=ax, label='points')
            fig.suptitle(f"profile {prof}: {PROFILE_NAMES[prof]}", fontweight='bold')
            plt.tight_layout()
            plt.savefig(f'ab_heatmap_profile{prof}.png', dpi=140)
            print(f"wrote ab_heatmap_profile{prof}.png")
    except Exception as e:
        print(f"(heat map skipped: {e})")

    # trajectory overlay, baseline vs best
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(4, 1, figsize=(11, 15), sharex=True)
        for st in (0, N_STAGES - 1):
            tel = np.zeros((4000, N_TELEM))
            r = fly(st, 20260729 + 7, 12.0, -50.0, kp, ki, kd,
                    omega_n, zeta, ki_att, 0, 1.0, False, 1, True, tel)
            m = tel[:r[13]]
            vh = np.hypot(m[:, 2], m[:, 3])
            axs[0].plot(m[:, 0], m[:, 1], label=f"stage {st}")
            axs[1].plot(m[:, 0], m[:, 4], label=f"stage {st} vz")
            axs[1].plot(m[:, 0], vh, '--', label=f"stage {st} |v_h|")
            axs[2].plot(m[:, 0], m[:, 5], label=f"stage {st} tilt")
            axs[2].plot(m[:, 0], m[:, 6], '--', label=f"stage {st} cmd")
            axs[3].plot(m[:, 0], m[:, 7], label=f"stage {st} servo 1")
            axs[3].plot(m[:, 0], m[:, 8], '--', label=f"stage {st} servo 2")
        for a, t in zip(axs, ('altitude (m)', 'velocity (m/s)', 'tilt from vertical (deg)',
                              'servo (deg)')):
            a.set_ylabel(t)
            a.grid(alpha=.4)
            a.legend(fontsize=7)
        axs[3].set_xlabel('time (s)')
        fig.suptitle('baseline vs best, full dispersion profile', fontweight='bold')
        plt.tight_layout()
        plt.savefig('ab_trajectory.png', dpi=140)
        print("wrote ab_trajectory.png")
    except Exception as e:
        print(f"(trajectory plot skipped: {e})")


if __name__ == "__main__":
    main()
