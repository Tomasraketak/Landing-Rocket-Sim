# Author: Tomas Michal 
# Project: Space Carrots RL Lander Physics Suite
# Description: Numba-Accelerated Grid Search + Aero-Feedforward ZEV (k=0.6, 100 runs)

import math
import random
import csv
import time
import numpy as np
import matplotlib.pyplot as plt
import multiprocessing
import concurrent.futures
from numba import njit, prange

try:
    from scipy.stats import gaussian_kde
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False

# ======================================================================
# --- GLOBAL PHYSICS CONSTANTS (For Numba JIT) ---
# ======================================================================
G = 9.81                 
RHO = 1.225              
CD = 1.0                 
DIAMETER = 0.105         
AREA = math.pi * (DIAMETER / 2)**2 
M_PROP = 0.330            
M_INITIAL = 3.2 
M_DRY = M_INITIAL - M_PROP         
TOTAL_IMPULSE = 288.82   
MASS_FLOW_RATIO = M_PROP / TOTAL_IMPULSE
H_START = 85.0           
THROTTLE_SPEED = 12.84      
THROTTLE_ACCEL = 257.0      
MOTOR_VARIANCE = 0.10
MPC_REPLAN_INTERVAL = 0.10
MPC_MAX_ITERATIONS = 15

TVC_SERVO_MAX = 10.0
TVC_MAX_SPEED = 500.0
TVC_MAX_ACCEL = 2000.0
TVC_RATIO = 2.0
NOMINAL_DIST = 0.7       # Distance from CG to nose motor pivot
HEIGHT_CG = 1.2
DAMPING_FACTOR = 0.1
L_CG_CP = 0.35           # Distance from CG to Center of Pressure (Weathercocking arm)

# IDEAL THRUST CURVE (Numpy Array for JIT)
THRUST_CURVE = np.array([
    [0.00, 0.0], [0.02, 215.0], [0.25, 222.0], [0.50, 228.0],
    [0.75, 230.0], [0.81, 228.0], [0.90, 190.0], [1.00, 165.0],
    [1.25, 125.0], [1.50, 80.0], [1.60, 40.0], [1.70, 10.0],
    [1.75, 0.0]
], dtype=np.float64)

# ======================================================================
# --- NUMBA JIT COMPILED CORE FUNCTIONS ---
# ======================================================================

@njit
def generate_noisy_curve(base_curve, variance):
    curve = np.zeros_like(base_curve)
    for i in range(base_curve.shape[0]):
        if i == 0 or i == base_curve.shape[0] - 1:
            curve[i, 0] = base_curve[i, 0]
            curve[i, 1] = base_curve[i, 1]
        else:
            noise = np.random.uniform(-variance, variance)
            curve[i, 0] = base_curve[i, 0]
            curve[i, 1] = max(0.0, base_curve[i, 1] * (1.0 + noise))
    return curve

@njit
def p_to_k_array(p):
    k = np.array([0.1, 0.1, 0.1, 0.1], dtype=np.float64)
    for i in range(4):
        idx = 3 - i
        fill_amount = p - i
        if fill_amount >= 1.0: k[idx] = 1.0
        elif fill_amount > 0: k[idx] = 0.1 + 0.9 * fill_amount
    return k

@njit
def get_raw_thrust(t_burn, curve):
    if t_burn >= 1.75: return 0.0
    for i in range(curve.shape[0] - 1):
        t1, f1 = curve[i, 0], curve[i, 1]
        t2, f2 = curve[i+1, 0], curve[i+1, 1]
        if t1 <= t_burn <= t2:
            return f1 + (f2 - f1) * ((t_burn - t1) / (t2 - t1))
    return 0.0

@njit
def get_k_factor(t_burn, k_param, t_start):
    if t_burn >= 1.75: return 0.0
    time_left = 1.75 - t_start
    segment_duration = max(0.1, time_left / 4.0)
    t_active = max(0.0, t_burn - t_start)
    segment = int(t_active / segment_duration)
    if segment > 3: segment = 3
    return k_param[segment]

@njit
def advance_throttle(act_k, target_k, step_dt):
    max_change = THROTTLE_SPEED * step_dt
    if abs(target_k - act_k) > max_change:
        return act_k + math.copysign(max_change, target_k - act_k)
    return target_k

@njit
def analytical_freefall(h_ign, vx_0, vz_0):
    delta_h = H_START - h_ign
    if delta_h <= 0.001: return vx_0, vz_0, 0.0
    vt_sq = (2 * M_INITIAL * G) / (RHO * CD * AREA)
    vt = math.sqrt(vt_sq)
    exp_term = math.exp(-2 * G * delta_h / vt_sq)
    val_under_sqrt = max(0.0, vt_sq - (vt_sq - vz_0**2) * exp_term)
    vz_ign = -math.sqrt(val_under_sqrt)
    u1 = min(0.9999, abs(vz_0) / vt)
    u2 = min(0.9999, abs(vz_ign) / vt)
    t_fall = (vt / G) * (math.atanh(u2) - math.atanh(u1))
    drag_const = (RHO * CD * AREA) / (2 * M_INITIAL)
    vx_ign = vx_0 / (1.0 + drag_const * vx_0 * t_fall)
    return vx_ign, vz_ign, t_fall

@njit
def fast_euler_projection(h_ign, vx_ign, vz_ign, target_k_param, curve, t_plan_start, mass_ign, act_k):
    dt_sim = 0.02
    h, vx, vz = h_ign, vx_ign, vz_ign
    current_mass = mass_ign
    t_burn = t_plan_start
    current_act_k = act_k
    
    while t_burn < 15.0:
        target_k = get_k_factor(t_burn, target_k_param, t_plan_start)
        
        v_imp = math.sqrt(vx**2 + vz**2 + 2.0 * G * max(0.0, h))
        if v_imp < 1.75 or vz >= 0.0:
            target_k = 0.1
            
        current_act_k = advance_throttle(current_act_k, target_k, dt_sim)
        thrust = get_raw_thrust(t_burn, curve) * current_act_k
        dm_dt = thrust * MASS_FLOW_RATIO
        
        v_rel_sq = vx**2 + vz**2
        v_rel = math.sqrt(v_rel_sq)
        drag_x = drag_z = 0.0
        if v_rel > 0.01:
            drag_force = 0.5 * RHO * CD * AREA * v_rel_sq
            drag_x = -drag_force * (vx / v_rel)
            drag_z = -drag_force * (vz / v_rel)
            
        safe_vz = max(0.5, abs(vz))
        t_go = max(0.1, (2.0 * max(0.1, h)) / safe_vz)
        
        req_a_x = -vx / t_go
        req_a_z = (abs(vz) / t_go) + G
        
        raw_target = math.atan2(req_a_x, req_a_z)
        max_tilt_deg = min(45.0, h * 3.0 + 5.0) 
        max_tilt = math.radians(max(0.0, max_tilt_deg))
        theta = max(-max_tilt, min(max_tilt, raw_target))
        
        ax = (thrust * math.sin(theta) + drag_x) / current_mass
        az = ((thrust * math.cos(theta) + drag_z) / current_mass) - G
        
        next_h = h + vz * dt_sim
        next_vz = vz + az * dt_sim
        
        if next_vz >= 0:
            fraction = -vz / (next_vz - vz) if next_vz != vz else 0.0
            return h + vz * dt_sim * fraction, vx + ax * dt_sim * fraction, 0.0
            
        if next_h < -1000.0: return next_h, vx, vz 
        
        h = next_h
        vx += ax * dt_sim
        vz = next_vz
        current_mass = max(M_DRY, current_mass - dm_dt * dt_sim)
        t_burn += dt_sim
        
    return h, vx, vz

@njit
def find_optimal_h_for_k(k_val, vx_0, vz_0):
    low_h, high_h = 0.0, H_START
    best_h = 0.0
    for _ in range(40):
        mid_h = (low_h + high_h) / 2.0
        vx_ign, vz_ign, _ = analytical_freefall(mid_h, vx_0, vz_0)
        k_arr = np.array([k_val, k_val, k_val, k_val], dtype=np.float64)
        h_fin, _, _ = fast_euler_projection(mid_h, vx_ign, vz_ign, k_arr, THRUST_CURVE, 0.0, M_INITIAL, 0.6) # Initial act_k=0.6
        
        if h_fin < 0.0: low_h = mid_h 
        else: high_h = mid_h; best_h = mid_h
            
    vx_ign, vz_ign, t_fall = analytical_freefall(best_h, vx_0, vz_0)
    return best_h, vx_ign, vz_ign, t_fall

@njit
def find_optimal_p_for_state(h_ign, vx_ign, vz_ign, t_plan_start, mass_ign, act_k, prev_p, has_prev_p, curve):
    low_p, high_p = 0.0, 4.0
    iterations = 25
    
    if has_prev_p:
        low_p = max(0.0, prev_p - 0.6)
        high_p = min(4.0, prev_p + 0.6)
        iterations = MPC_MAX_ITERATIONS
        
    h_max, _, _ = fast_euler_projection(h_ign, vx_ign, vz_ign, p_to_k_array(high_p), curve, t_plan_start, mass_ign, act_k)
    if h_max < -0.05: 
        if high_p < 4.0:
            high_p = 4.0
            h_max, _, _ = fast_euler_projection(h_ign, vx_ign, vz_ign, p_to_k_array(high_p), curve, t_plan_start, mass_ign, act_k)
            if h_max < -0.05: return 4.0, p_to_k_array(4.0), h_max, 1 
        else:
            return 4.0, p_to_k_array(4.0), h_max, 1
            
    h_min, _, _ = fast_euler_projection(h_ign, vx_ign, vz_ign, p_to_k_array(low_p), curve, t_plan_start, mass_ign, act_k)
    if h_min > 0.05: 
        if low_p > 0.0:
            low_p = 0.0
            h_min, _, _ = fast_euler_projection(h_ign, vx_ign, vz_ign, p_to_k_array(low_p), curve, t_plan_start, mass_ign, act_k)
            if h_min > 0.05: return 0.0, p_to_k_array(0.0), h_min, 2 
        else:
            return 0.0, p_to_k_array(0.0), h_min, 2

    best_p = 4.0
    for _ in range(iterations):
        mid_p = (low_p + high_p) / 2.0
        h_end, _, _ = fast_euler_projection(h_ign, vx_ign, vz_ign, p_to_k_array(mid_p), curve, t_plan_start, mass_ign, act_k)
        if h_end > 0.0: high_p = mid_p 
        else: low_p = mid_p; best_p = mid_p
        
    k_array = p_to_k_array(best_p)
    h_fin, _, _ = fast_euler_projection(h_ign, vx_ign, vz_ign, k_array, curve, t_plan_start, mass_ign, act_k)
    
    if abs(h_fin) > 0.05: return best_p, k_array, h_fin, 3 
    return best_p, k_array, h_fin, 0 

@njit
def simulate_tvc_descent(t_ign, curve, vx_0, vz_0, kp, ki, kd, record_telemetry, flight_id):
    dt_phys = 0.001 
    h, vx, vz = H_START, vx_0, vz_0
    pos_x = 0.0
    theta = math.atan2(-vx, -vz) if vz < 0 else 0.0
    omega = 0.0
    current_mass = M_INITIAL
    t_total, t_burn = 0.0, 0.0
    engine_on = False
    actual_ignition_height = 0.0
    
    current_k_param = np.array([1.0, 1.0, 1.0, 1.0], dtype=np.float64)
    current_plan_start = 0.0
    last_p_val = 0.0
    has_prev_p = False
    
    tvc_pos, tvc_vel = 0.0, 0.0
    err_int, prev_err = 0.0, 0.0
    
    # Initialize throttle at 0.6 as requested
    actual_k = 0.6 
    target_k = actual_k
    k_planned = actual_k
    k_vel = 0.0
    panic_override = False
    
    next_replan_time = MPC_REPLAN_INTERVAL
    step_count = 0
    filtered_target_theta = 0.0
    
    telemetry_buffer = np.zeros((15000, 17), dtype=np.float64)
    telem_count = 0
    
    while t_total < 15.0:
        if h <= 0.0: break
        if engine_on and vz >= 0.0: break
        
        if t_total >= t_ign and not engine_on:
            engine_on = True
            actual_ignition_height = h
            p, new_k, _, _ = find_optimal_p_for_state(h, vx, vz, 0.0, current_mass, actual_k, last_p_val, False, curve)
            current_k_param = new_k
            last_p_val = p
            has_prev_p = True
            
        if engine_on and t_burn >= next_replan_time - 1e-6:
            p_val, new_k, p_h_fin, status = find_optimal_p_for_state(h, vx, vz, t_burn, current_mass, actual_k, last_p_val, has_prev_p, curve)
            if status == 1: 
                current_k_param = np.array([1.0, 1.0, 1.0, 1.0], dtype=np.float64)
                panic_override = True
            else: 
                current_k_param = new_k
                panic_override = False
                
            current_plan_start = t_burn
            last_p_val = p_val
            has_prev_p = True
            next_replan_time += MPC_REPLAN_INTERVAL

        if engine_on and step_count % 10 == 0:
            if panic_override:
                target_k = 1.0
                k_planned = 1.0
            else:
                k_planned = get_k_factor(t_burn, current_k_param, current_plan_start)
                expected_thrust = get_raw_thrust(t_burn, THRUST_CURVE) * k_planned
                act_raw = get_raw_thrust(t_burn, curve)
                if act_raw > 1.0:
                    target_k = max(0.1, min(1.0, expected_thrust / act_raw))
                else: 
                    target_k = k_planned

            v_imp = math.sqrt(vx**2 + vz**2 + 2.0 * G * max(0.0, h))
            if v_imp < 1.75 or vz >= 0.0:
                target_k = 0.1
                k_planned = 0.1

        error_k = target_k - actual_k
        if abs(error_k) < 0.001:
            actual_k = target_k; k_vel = 0.0
        else:
            direction_k = 1.0 if error_k > 0 else -1.0
            max_safe_vel_k = math.sqrt(2.0 * THROTTLE_ACCEL * abs(error_k))
            target_vel_k = direction_k * min(THROTTLE_SPEED, max_safe_vel_k)
            vel_error_k = target_vel_k - k_vel
            max_v_change_k = THROTTLE_ACCEL * dt_phys
            if abs(vel_error_k) > max_v_change_k: k_vel += (1.0 if vel_error_k > 0 else -1.0) * max_v_change_k
            else: k_vel = target_vel_k
            actual_k += k_vel * dt_phys
            if (error_k > 0 and actual_k > target_k) or (error_k < 0 and actual_k < target_k):
                actual_k = target_k; k_vel = 0.0

        act_raw = get_raw_thrust(t_burn, curve) if engine_on else 0.0
        actual_thrust = act_raw * actual_k if engine_on else 0.0

        if abs(vz) > 0.1:
            safe_vz = max(0.5, abs(vz))
            t_go = max(0.1, (2.0 * max(0.1, h)) / safe_vz)
            req_a_x = -vx / t_go
            req_a_z = (abs(vz) / t_go) + G
            raw_target = math.atan2(req_a_x, req_a_z)
            
            max_tilt_deg = min(45.0, h * 3.0 + 5.0) 
            max_tilt = math.radians(max(0.0, max_tilt_deg))
            clamped_target = max(-max_tilt, min(max_tilt, raw_target))
        else: 
            clamped_target = 0.0
            
        filtered_target_theta += (clamped_target - filtered_target_theta) * 0.20
        theta_err = filtered_target_theta - theta
        
        # --- ACTIVE AERODYNAMIC FEEDFORWARD ---
        tvc_feedforward = 0.0
        v_rel_sq = vx**2 + vz**2
        
        if v_rel_sq > 1.0 and actual_thrust > 1.0 and engine_on:
            flight_path_angle = math.atan2(-vx, -vz)
            alpha = flight_path_angle - theta
            
            q = 0.5 * RHO * v_rel_sq
            C_N = 2.0 * math.sin(alpha)
            F_N = q * AREA * C_N
            
            # Tractor configuration: CP is behind CG, wind pushes tail away
            aero_torque = F_N * L_CG_CP
            
            # Calculate required TVC angle to perfectly cancel this torque
            req_sin = aero_torque / (actual_thrust * NOMINAL_DIST)
            req_sin = max(-0.1736, min(0.1736, req_sin)) # Limit feedforward to ~10 deg physical tilt
            tvc_feedforward = math.degrees(math.asin(req_sin)) * TVC_RATIO # Map physical tilt back to servo angle
            
        p_val_pid = kp * theta_err
        d_val_pid = kd * ((theta_err - prev_err) / dt_phys)
        prev_err = theta_err
        
        temp_i_val = ki * (err_int + theta_err * dt_phys) if engine_on else 0.0
        
        # Add PID output + Feedforward Compensation
        raw_tvc = -(p_val_pid + temp_i_val + d_val_pid) * TVC_SERVO_MAX + tvc_feedforward
        
        if raw_tvc > TVC_SERVO_MAX:
            target_tvc = TVC_SERVO_MAX
            if engine_on and theta_err < 0: err_int += theta_err * dt_phys
        elif raw_tvc < -TVC_SERVO_MAX:
            target_tvc = -TVC_SERVO_MAX
            if engine_on and theta_err > 0: err_int += theta_err * dt_phys
        else:
            target_tvc = raw_tvc
            if engine_on: err_int += theta_err * dt_phys
        
        error_tvc = target_tvc - tvc_pos
        if abs(error_tvc) < 0.01: tvc_pos = target_tvc; tvc_vel = 0.0
        else:
            direction_tvc = 1.0 if error_tvc > 0 else -1.0
            max_safe_vel_tvc = math.sqrt(2.0 * TVC_MAX_ACCEL * abs(error_tvc))
            target_vel_tvc = direction_tvc * min(TVC_MAX_SPEED, max_safe_vel_tvc)
            vel_error_tvc = target_vel_tvc - tvc_vel
            max_v_change_tvc = TVC_MAX_ACCEL * dt_phys
            if abs(vel_error_tvc) > max_v_change_tvc: tvc_vel += (1.0 if vel_error_tvc > 0 else -1.0) * max_v_change_tvc
            else: tvc_vel = target_vel_tvc
            tvc_pos += tvc_vel * dt_phys
            if (error_tvc > 0 and tvc_pos > target_tvc) or (error_tvc < 0 and tvc_pos < target_tvc):
                tvc_pos = target_tvc; tvc_vel = 0.0
                
        if engine_on: current_mass = max(M_DRY, current_mass - (actual_thrust * MASS_FLOW_RATIO * dt_phys))
            
        tvc_deflection_rad = math.radians(tvc_pos / TVC_RATIO)
        total_thrust_angle = theta + tvc_deflection_rad
        
        f_thrust_z = actual_thrust * math.cos(total_thrust_angle)
        f_thrust_x = actual_thrust * math.sin(total_thrust_angle)
        
        drag_x = drag_z = 0.0
        if v_rel_sq > 0.01:
            v_rel = math.sqrt(v_rel_sq)
            drag_force = 0.5 * RHO * CD * AREA * v_rel_sq
            drag_x = -drag_force * (vx / v_rel)
            drag_z = -drag_force * (vz / v_rel)
            
        torque_thrust = -actual_thrust * math.sin(tvc_deflection_rad) * NOMINAL_DIST
        moi = (1.0/12.0) * current_mass * (HEIGHT_CG**2)
        aero_torque = 0.0
        if v_rel_sq > 1.0:
            alpha_aero = math.atan2(-vx, -vz) - theta
            aero_torque = 0.5 * RHO * v_rel_sq * AREA * 0.6 * math.sin(alpha_aero) * 2.0 - DAMPING_FACTOR * omega * math.sqrt(v_rel_sq) * moi
            
        ax = (f_thrust_x + drag_x) / current_mass
        az = (f_thrust_z + drag_z) / current_mass - G
        alpha = (torque_thrust + aero_torque) / moi
        
        next_h = h + vz * dt_phys
        if next_h <= 0.0:
            fraction = h / -vz if vz < -0.0001 else 0.0
            h = 0.0
            vx += ax * dt_phys * fraction
            vz += az * dt_phys * fraction
            break
            
        vx += ax * dt_phys
        vz += az * dt_phys
        omega += alpha * dt_phys
        pos_x += vx * dt_phys
        h = next_h
        theta += omega * dt_phys
        
        if record_telemetry and step_count % 50 == 0:
            exp_raw = get_raw_thrust(t_burn, THRUST_CURVE) if engine_on else 0.0
            motor_var = (act_raw / exp_raw - 1.0)*100.0 if exp_raw > 0.1 else 0.0
            
            telemetry_buffer[telem_count, 0] = flight_id
            telemetry_buffer[telem_count, 1] = vx_0
            telemetry_buffer[telem_count, 2] = vz_0
            telemetry_buffer[telem_count, 3] = t_total
            telemetry_buffer[telem_count, 4] = max(0.0, h)
            telemetry_buffer[telem_count, 5] = vz
            telemetry_buffer[telem_count, 6] = vx
            telemetry_buffer[telem_count, 7] = math.degrees(theta)
            telemetry_buffer[telem_count, 8] = math.degrees(filtered_target_theta)
            telemetry_buffer[telem_count, 9] = math.degrees(theta_err)
            telemetry_buffer[telem_count, 10] = tvc_pos
            telemetry_buffer[telem_count, 11] = k_planned
            telemetry_buffer[telem_count, 12] = actual_k
            telemetry_buffer[telem_count, 13] = actual_thrust
            telemetry_buffer[telem_count, 14] = act_raw
            telemetry_buffer[telem_count, 15] = actual_k * 100.0
            telemetry_buffer[telem_count, 16] = motor_var
            telem_count += 1

        t_total += dt_phys
        if engine_on: t_burn += dt_phys
        step_count += 1
            
    return max(0.0, h), vx, vz, math.degrees(theta), actual_ignition_height, telemetry_buffer, telem_count

@njit(parallel=True)
def run_grid_search_numba(kp_arr, ki_arr, kd_arr, vx_arr, vz_arr, runs_per_config):
    n_kp = len(kp_arr)
    n_ki = len(ki_arr)
    n_kd = len(kd_arr)
    total_combinations = n_kp * n_ki * n_kd
    
    successes = np.zeros(total_combinations, dtype=np.int32)
    penalties = np.zeros(total_combinations, dtype=np.float64)
    
    for idx in prange(total_combinations):
        i = idx // (n_ki * n_kd)
        rem = idx % (n_ki * n_kd)
        j = rem // n_kd
        k = rem % n_kd
        
        kp, ki, kd = kp_arr[i], ki_arr[j], kd_arr[k]
        
        succ = 0
        pen = 0.0
        
        for vx_idx in range(len(vx_arr)):
            vx = vx_arr[vx_idx]
            for vz_idx in range(len(vz_arr)):
                vz = vz_arr[vz_idx]
                for run in range(runs_per_config):
                    k_fixed = min(0.98, 0.82 + (abs(vx) / 15.0) * 0.15)
                    h_safe_ideal, _, _, _ = find_optimal_h_for_k(k_fixed, vx, vz)
                    v_avg = vz - (9.81 * 0.15)
                    h_cmd = h_safe_ideal + abs(v_avg * 0.30)
                    _, _, t_cmd = analytical_freefall(h_cmd, vx, vz)
                    
                    delay = np.random.uniform(0.1, 0.3)
                    t_ign = t_cmd + delay
                    noisy_curve = generate_noisy_curve(THRUST_CURVE, MOTOR_VARIANCE)
                    
                    h_fin, vx_fin, vz_fin, th_fin, _, _, _ = simulate_tvc_descent(
                        t_ign, noisy_curve, vx, vz, kp, ki, kd, False, 0
                    )
                    
                    ok = abs(vz_fin) < 3.0 and abs(vx_fin) < 0.75 and abs(th_fin) < 10.0
                    if ok: succ += 1
                    pen += (abs(vz_fin) / 3.0)**2 + (abs(vx_fin) / 0.75)**2 + (abs(th_fin) / 10.0)**2
                    
        successes[idx] = succ
        penalties[idx] = pen
        
    return successes, penalties

# ======================================================================
# MULTIPROCESSING WORKER TASK (For final telemetry generation only)
# ======================================================================
def worker_task(params):
    flight_id, vx, vz, kp, ki, kd, record_telemetry = params
    
    k_fixed = min(0.98, 0.82 + (abs(float(vx)) / 15.0) * 0.15)
    h_safe_ideal, _, _, _ = find_optimal_h_for_k(k_fixed, vx, vz)
    
    v_avg = float(vz) - (9.81 * 0.15)
    worst_case_fall_distance = abs(v_avg * 0.30)
    
    h_cmd = h_safe_ideal + worst_case_fall_distance
    _, _, t_cmd = analytical_freefall(h_cmd, vx, vz)
    
    ignition_delay = random.uniform(0.1, 0.3)
    actual_t_ign = t_cmd + ignition_delay
    
    noisy_curve = generate_noisy_curve(THRUST_CURVE, MOTOR_VARIANCE)
    
    h_fin, vx_fin, vz_fin, theta_fin, actual_h_ign, telem_buf, telem_len = simulate_tvc_descent(
        t_ign=actual_t_ign, 
        curve=noisy_curve, 
        vx_0=vx, vz_0=vz, 
        kp=kp, ki=ki, kd=kd, 
        record_telemetry=record_telemetry,
        flight_id=flight_id
    )
    
    ok_vz = abs(vz_fin) < 3.0
    ok_vx = abs(vx_fin) < 0.75
    ok_th = abs(theta_fin) < 10.0
    is_success = ok_vz and ok_vx and ok_th
    
    # Extract only valid telemetry rows
    valid_telem = telem_buf[:telem_len].tolist()
    
    return {
        'flight_id': flight_id,
        'vx_0': vx,
        'vz_0': vz,
        'delay': ignition_delay,
        'h_cmd': h_cmd,
        'actual_h_ign': actual_h_ign,
        'vx_fin': vx_fin,
        'vz_fin': vz_fin,
        'theta_fin': theta_fin,
        'tvc_fin': telem_buf[telem_len-1, 10] if telem_len > 0 else 0.0,
        'is_success': is_success,
        'telemetry': valid_telem
    }


if __name__ == "__main__":
    import pandas as pd
    
    vx_range = np.array([float(x) for x in range(0, 16, 3)], dtype=np.float64)     
    vz_range = np.array([float(x) for x in range(-35, -61, -3)], dtype=np.float64) 
    
    # GRID SEARCH CONFIG
    grid_runs_per_config = 3 
    flights_per_eval = len(vx_range) * len(vz_range) * grid_runs_per_config 
    
    stages = [
        {"name": "COARSE (Rozlišení 0.25)", "step": 0.25, "range_kp": [1.75, 2.5], "range_ki": [0.25, 1], "range_kd": [0.5, 1.75]},
        {"name": "MEDIUM (Rozlišení 0.10)", "step": 0.10, "radius": 0.20},
        {"name": "FINE (Rozlišení 0.05)", "step": 0.05, "radius": 0.10},
        {"name": "ULTRA-FINE (Rozlišení 0.01)", "step": 0.01, "radius": 0.03}
    ]
    
    best_kp, best_ki, best_kd = 3.0, 1.5, 1.5
    num_cores = multiprocessing.cpu_count()
    
    print(f"======================================================================")
    print(f"STARTING NUMBA-ACCELERATED COARSE-TO-FINE PID GRID SEARCH OPTIMIZER")
    print(f"Algorithm: Gravity-Compensated ZEV with Active Aero-Feedforward (k=0.6)")
    print(f"Bypassing GIL: Utilizing {num_cores} cores natively in C-Speed.")
    print(f"Flights per PID evaluation: {flights_per_eval} (100 runs per state)")
    print(f"======================================================================")
    
    print("Pre-compiling Numba JIT (10 sekund)...")
    run_grid_search_numba(np.array([3.0]), np.array([1.5]), np.array([1.5]), np.array([0.0]), np.array([-35.0]), 1)
    
    for stage_idx, stage in enumerate(stages):
        print(f"\n--- {stage['name']} ---")
        
        s = stage["step"]
        if stage_idx == 0:
            kp_grid = np.arange(stage["range_kp"][0], stage["range_kp"][1] + (s*0.1), s)
            ki_grid = np.arange(stage["range_ki"][0], stage["range_ki"][1] + (s*0.1), s)
            kd_grid = np.arange(stage["range_kd"][0], stage["range_kd"][1] + (s*0.1), s)
        else:
            r = stage["radius"]
            kp_grid = np.arange(best_kp - r, best_kp + r + (s*0.1), s)
            ki_grid = np.arange(max(0.0, best_ki - r), best_ki + r + (s*0.1), s)
            kd_grid = np.arange(max(0.0, best_kd - r), best_kd + r + (s*0.1), s)
            
        kp_grid = np.unique(np.round(kp_grid, 2))
        ki_grid = np.unique(np.round(ki_grid, 2))
        kd_grid = np.unique(np.round(kd_grid, 2))
        
        total_evals = len(kp_grid) * len(ki_grid) * len(kd_grid)
        total_stage_flights = total_evals * flights_per_eval
        print(f"Testing {total_evals} combinations ({total_stage_flights} flights)...")
        
        t0 = time.time()
        successes, penalties = run_grid_search_numba(kp_grid, ki_grid, kd_grid, vx_range, vz_range, grid_runs_per_config)
        t1 = time.time()
        
        best_idx = -1
        stage_best_success = -1
        stage_best_penalty = float('inf')
        
        for idx in range(total_evals):
            succ = successes[idx]
            pen = penalties[idx]
            
            # Print significant results
            if (succ / flights_per_eval) * 100 >= 80.0 or idx % max(1, (total_evals // 10)) == 0:
                print(f"Eval {idx+1:04d}/{total_evals} | KP: {kp_grid[idx // (len(ki_grid) * len(kd_grid))]:5.2f}, KI: {ki_grid[(idx % (len(ki_grid) * len(kd_grid))) // len(kd_grid)]:5.2f}, KD: {kd_grid[idx % len(kd_grid)]:5.2f} -> Success: {(succ / flights_per_eval) * 100:5.1f}% (Penalty: {pen:6.1f})")
            
            if succ > stage_best_success or (succ == stage_best_success and pen < stage_best_penalty):
                stage_best_success = succ
                stage_best_penalty = pen
                best_idx = idx
                
        n_ki, n_kd = len(ki_grid), len(kd_grid)
        i = best_idx // (n_ki * n_kd)
        rem = best_idx % (n_ki * n_kd)
        j = rem // n_kd
        k = rem % n_kd
        
        best_kp, best_ki, best_kd = kp_grid[i], ki_grid[j], kd_grid[k]
        
        print(f">> BEST IN STAGE: KP={best_kp:.2f}, KI={best_ki:.2f}, KD={best_kd:.2f} (Success: {(stage_best_success/flights_per_eval)*100:.1f}%)")
        print(f">> Stage time: {t1-t0:.2f}s ({total_stage_flights / max(0.001, t1-t0):.0f} simulací/s)")

    print(f"\n======================================================================")
    print(f"OPTIMIZATION COMPLETE!")
    print(f"ABSOLUTE BEST PID CONSTANTS FOUND: KP = {best_kp:.2f}, KI = {best_ki:.2f}, KD = {best_kd:.2f}")
    print(f"======================================================================\n")

    print("Spouštím finální testovací průlet (100 letů na stav) s vítězným PID a ukládám Data...")
    final_runs_per_config = 100
    total_final_flights = len(vx_range) * len(vz_range) * final_runs_per_config
    
    csv_file = open('monte_carlo_logs.csv', 'w', newline='', encoding='utf-8')
    csv_writer = csv.writer(csv_file, delimiter=';') 
    csv_writer.writerow(['Flight_ID', 'Vx_0', 'Vz_0', 'Time(s)', 'Height(m)', 'Vz(m/s)', 'Vx(m/s)', 'Theta(deg)', 'TargetTheta(deg)', 'ThetaErr(deg)', 'TVC(deg)', 'k_planned', 'k_actual', 'Thrust(N)', 'ThrustRaw(N)', 'Throttle(%)', 'MotorVar(%)'])
    
    success_vz_count = success_vx_count = success_theta_count = success_all_count = 0
    flight_id = 1
    
    results_vx_0, results_vz_0, results_success = [], [], []
    flight_meta_dict = {}
    
    final_tasks = []
    for vx in vx_range:
        for vz in vz_range:
            for run in range(final_runs_per_config):
                final_tasks.append((flight_id, vx, vz, best_kp, best_ki, best_kd, True))
                flight_id += 1

    with concurrent.futures.ProcessPoolExecutor(max_workers=num_cores) as executor:
        futures = [executor.submit(worker_task, task) for task in final_tasks]
        
        for future in concurrent.futures.as_completed(futures):
            res = future.result()
            
            vz_fin = res['vz_fin']
            vx_fin = res['vx_fin']
            th_fin = res['theta_fin']
            is_success = res['is_success']
            
            flight_meta_dict[res['flight_id']] = res
            
            if abs(vz_fin) < 3.0: success_vz_count += 1
            if abs(vx_fin) < 0.75: success_vx_count += 1
            if abs(th_fin) < 10.0: success_theta_count += 1
            if is_success: success_all_count += 1
            
            results_vx_0.append(res['vx_0'])
            results_vz_0.append(res['vz_0'])
            results_success.append(is_success)
            
            for row in res['telemetry']:
                csv_writer.writerow(row)
                
            status_str = "SUCCESS" if is_success else "FAILURE"
            if res['flight_id'] % 100 == 0:
                print(f"Final Flight {res['flight_id']:4d}/{total_final_flights} | Impact: Vx={vx_fin:5.2f}m/s, Vz={vz_fin:6.2f}m/s, Theta={th_fin:5.1f}° -> {status_str}")

    csv_file.close()

    print("\n======================================================================")
    print("MONTE CARLO SIMULATION RESULTS (BEST PID)")
    print("======================================================================")
    print(f"Total flights: {total_final_flights}")
    print(f"Successful vertical velocity (|Vz| < 3.0 m/s)  : {success_vz_count} ({(success_vz_count/total_final_flights)*100:.1f} %)")
    print(f"Successful horizontal velocity (|Vx| < 0.75 m/s): {success_vx_count} ({(success_vx_count/total_final_flights)*100:.1f} %)")
    print(f"Successful landing angle (|Theta| < 10.0°)    : {success_theta_count} ({(success_theta_count/total_final_flights)*100:.1f} %)")
    print(f"FULLY SUCCESSFUL LANDINGS (All conditions)    : {success_all_count} ({(success_all_count/total_final_flights)*100:.1f} %)")
    print("======================================================================")

    import pandas as pd
    try:
        vx_unique = sorted(list(set(results_vx_0)))
        vz_unique = sorted(list(set(results_vz_0)))
        heatmap = np.zeros((len(vz_unique), len(vx_unique)))
        
        for i, vz_val in enumerate(vz_unique):
            for j, vx_val in enumerate(vx_unique):
                mask = (np.array(results_vx_0) == vx_val) & (np.array(results_vz_0) == vz_val)
                if np.sum(mask) > 0:
                    heatmap[i, j] = np.mean(np.array(results_success, dtype=int)[mask]) * 100
                    
        fig, ax = plt.subplots(figsize=(10, 8))
        cax = ax.imshow(heatmap, origin='lower', cmap='RdYlGn', vmin=0, vmax=100)
        
        ax.set_xticks(np.arange(len(vx_unique)))
        ax.set_yticks(np.arange(len(vz_unique)))
        ax.set_xticklabels([f"{v:.1f}" for v in vx_unique])
        ax.set_yticklabels([f"{v:.1f}" for v in vz_unique])
        
        plt.colorbar(cax, label='Success Rate (%)')
        plt.xlabel('Initial Horizontal Velocity Vx (m/s)', fontsize=12)
        plt.ylabel('Initial Vertical Velocity Vz (m/s)', fontsize=12)
        plt.title('Success Rate Heatmap by Initial Conditions', fontsize=14, fontweight='bold')
        
        for i in range(len(vz_unique)):
            for j in range(len(vx_unique)):
                color = "black" if 30 < heatmap[i, j] < 70 else "white"
                ax.text(j, i, f"{heatmap[i, j]:.0f}%", ha="center", va="center", color=color, fontweight='bold')
                
        plt.tight_layout()
        plt.savefig('landing_success_heatmap.png', dpi=300)
    except Exception as e:
        pass

    try:
        failed_flights = [f for f in flight_meta_dict.values() if not f['is_success']]
        
        if len(failed_flights) > 0:
            for f in failed_flights:
                f['penalty'] = (abs(f['vz_fin']) / 3.0)**2 + (abs(f['vx_fin']) / 0.75)**2 + (abs(f['theta_fin']) / 10.0)**2
                
            failed_flights.sort(key=lambda x: x['penalty'], reverse=True)
            
            worst_5 = failed_flights[:5]
            remaining = failed_flights[5:]
            random_5 = random.sample(remaining, min(5, len(remaining))) if remaining else []
            selected_flights = worst_5 + random_5
            
            df = pd.read_csv('monte_carlo_logs.csv', delimiter=';')
            
            fig, axs = plt.subplots(4, 1, figsize=(12, 18), sharex=True)
            fig.suptitle('Analysis of Failed Flights (5 Worst + Up to 5 Random)', fontsize=16, fontweight='bold')
            
            cmap = plt.get_cmap('tab10')
            
            for idx, meta in enumerate(selected_flights):
                fid = meta['flight_id']
                f_df = df[df['Flight_ID'] == fid].copy()
                
                f_df['Height(m)'] = pd.to_numeric(f_df['Height(m)'])
                f_df['Vx(m/s)'] = pd.to_numeric(f_df['Vx(m/s)'])
                f_df['Vz(m/s)'] = pd.to_numeric(f_df['Vz(m/s)'])
                f_df['Theta(deg)'] = pd.to_numeric(f_df['Theta(deg)'])
                f_df['TargetTheta(deg)'] = pd.to_numeric(f_df['TargetTheta(deg)'])
                f_df['TVC(deg)'] = pd.to_numeric(f_df['TVC(deg)'])
                f_df['Throttle(%)'] = pd.to_numeric(f_df['Throttle(%)'])
                
                color = cmap(idx % 10)
                flight_label = f"F{fid} (Worst)" if idx < len(worst_5) else f"F{fid} (Rand)"
                
                axs[0].plot(f_df['Height(m)'], f_df['Vx(m/s)'], color=color, linestyle='-', label=f"{flight_label} Vx")
                axs[0].plot(f_df['Height(m)'], f_df['Vz(m/s)'], color=color, linestyle='--', alpha=0.7)
                
                h_cmd = meta['h_cmd']
                h_ign = meta['actual_h_ign']
                
                axs[0].scatter([h_cmd], [0], color=color, marker='v', s=100, zorder=5) 
                axs[0].scatter([h_ign], [0], color=color, marker='*', s=150, zorder=5) 
                
                axs[1].plot(f_df['Height(m)'], f_df['Theta(deg)'], color=color, linestyle='-')
                axs[1].plot(f_df['Height(m)'], f_df['TargetTheta(deg)'], color=color, linestyle='--', alpha=0.7)
                axs[1].scatter([h_cmd], [0], color=color, marker='v', s=100, zorder=5)
                axs[1].scatter([h_ign], [0], color=color, marker='*', s=150, zorder=5)
                
                axs[2].plot(f_df['Height(m)'], f_df['TVC(deg)'], color=color, linestyle='-')
                axs[2].scatter([h_cmd], [0], color=color, marker='v', s=100, zorder=5)
                axs[2].scatter([h_ign], [0], color=color, marker='*', s=150, zorder=5)
                
                axs[3].plot(f_df['Height(m)'], f_df['Throttle(%)'], color=color, linestyle='-')
                axs[3].scatter([h_cmd], [0], color=color, marker='v', s=100, zorder=5)
                axs[3].scatter([h_ign], [0], color=color, marker='*', s=150, zorder=5)

            axs[0].set_ylabel('Velocity (m/s)')
            axs[0].set_title('Vx (solid) and Vz (dashed)')
            axs[0].grid(True, linestyle='--', alpha=0.6)
            
            axs[1].set_ylabel('Angle (deg)')
            axs[1].set_title('Theta (solid) and Target Theta (dashed)')
            axs[1].grid(True, linestyle='--', alpha=0.6)
            
            axs[2].set_ylabel('TVC Angle (deg)')
            axs[2].set_title('TVC Deflection')
            axs[2].grid(True, linestyle='--', alpha=0.6)
            
            axs[3].set_ylabel('Throttle (%)')
            axs[3].set_title('Engine Throttle')
            axs[3].set_xlabel('Height (m)')
            axs[3].grid(True, linestyle='--', alpha=0.6)
            
            axs[3].invert_xaxis()
            
            from matplotlib.lines import Line2D
            custom_lines = [
                Line2D([0], [0], color='black', marker='v', linestyle='None', markersize=10, label='Command Issued'),
                Line2D([0], [0], color='black', marker='*', linestyle='None', markersize=15, label='Motor Ignited')
            ]
            fig.legend(handles=custom_lines, loc='upper right', bbox_to_anchor=(0.95, 0.98))
            axs[0].legend(loc='center left', bbox_to_anchor=(1, 0.5), fontsize=8)
            
            plt.tight_layout(rect=[0, 0, 0.9, 0.98])
            plt.savefig('landing_failure_analysis.png', dpi=300)
            print("Graf 'landing_failure_analysis.png' pro diagnostiku selhání byl úspěšně vygenerován.")
        else:
            print("Žádné lety neselhaly! (100% úspěšnost) - Diagnostický graf nebyl vygenerován.")
            
    except Exception as e:
        print(f"\nNote: Failure analysis plot was not generated due to error: {e}")
