import os
import sys
import importlib.util
import numpy as np

SIM_MODELS_DIR = os.path.dirname(os.path.abspath(__file__))
TESTS_DIR = os.path.abspath(os.path.join(SIM_MODELS_DIR, ".."))
if SIM_MODELS_DIR not in sys.path:
    sys.path.insert(0, SIM_MODELS_DIR)

from core_types import SensorInput, SystemConfig

def list_folder_models(folder_name):
    folder_path = os.path.join(TESTS_DIR, folder_name)
    if not os.path.exists(folder_path):
        return []
    return sorted([
        f for f in os.listdir(folder_path)
        if f.endswith(".py") and f != "__init__.py"
    ])

def load_module_from_folder(folder_name, file_name):
    path = os.path.join(TESTS_DIR, folder_name, file_name)
    mod_name = file_name.replace(".py", "").replace(" ", "_")
    s = importlib.util.spec_from_file_location(mod_name, path)
    m = importlib.util.module_from_spec(s)
    s.loader.exec_module(m)
    return m

def load_circuit(circuit_file):
    m = load_module_from_folder("Circuits", circuit_file)
    for attr in dir(m):
        if attr.startswith("build_") and attr.endswith("_circuit"):
            return getattr(m, attr)()
    raise ValueError(f"No build_*_circuit function found in {circuit_file}")

def build_controller(tc_file, ride_mode="race", tc_level=3):
    m = load_module_from_folder("Traction Control Models", tc_file)
    try:
        return m.ProductionSBKController(SystemConfig(), mode=ride_mode, tc_level=tc_level)
    except TypeError:
        return m.ProductionSBKController(SystemConfig(), mode=ride_mode)

def create_tyre_instance(tyre_file):
    m = load_module_from_folder("Tyre Models", tyre_file)
    return m.CombinedTyreThermalModel()

def simulate_lap(
    ctrl,
    track,
    vehicle_file="BMW_M_1000_RR_SBK_26.py",
    rider_file="WorldSBK_rider.py",
    tyre_phys=None,
    current_wear=0.0,
    is_wet=False,
    record_50hz=False,
):
    veh_mod = load_module_from_folder("Vehicle models", vehicle_file)
    rid_mod = load_module_from_folder("Rider models", rider_file)

    cfg = SystemConfig()
    total_length = sum(seg[1] for seg in track)

    eff_wear = float(np.clip(current_wear, 0.0, 1.0))
    wear_grip_mult = 1.0 - 0.135 * (eff_wear ** 1.25)
    mu_base_scale = (1.0 if is_wet else (1.28 / 1.42)) * wear_grip_mult

    rider_aggression = float(np.clip(1.0 - 0.13 * (eff_wear ** 1.25), 0.85, 1.0))
    rider_max_lean = float(np.clip(58.0 - 3.2 * (eff_wear ** 1.2), 54.0, 58.0))

    plant = veh_mod.MotorcyclePlant(cfg, v0=70.0, mu_peak=track[0][3] * mu_base_scale)
    s_dist, t, lean_deg = 0.0, 0.0, 0.0
    unstable_steps, slide_catches, top_kmh, slip_err_sq = 0, 0, 0.0, []
    rider_panic_timer, rider_caution_timer = 0.0, 0.0
    step_idx, lap_wear_added = 0, 0.0
    temp_samples, trace_50hz = [], []

    while s_dist < total_length and t < 240.0:
        seg_name, radius, raw_mu, dist_to_end, next_radius, raw_next_mu = rid_mod.get_segment(track, s_dist)

        t_state = tyre_phys.step(
            cfg.dt, plant.v, getattr(plant, "last_sr", 0.03),
            lean_deg, getattr(plant, "last_th", 0.0), eff_wear
        )
        temp_samples.append(t_state["temp"])

        phys_mult = t_state["thermal_eff"]
        mu_surf = raw_mu * mu_base_scale * phys_mult
        next_mu = raw_next_mu * mu_base_scale * phys_mult
        plant.mu_peak = mu_surf

        base_opt = 0.088 if is_wet else 0.12
        opt_slip = max(0.065, base_opt * (1.0 - 0.18 * eff_wear) * t_state["thermal_eff"])
        plant.slip_peak = opt_slip

        a_lat = (plant.v ** 2) / radius if np.isfinite(radius) else 0.0
        target_lean = float(np.clip(np.degrees(np.arctan2(a_lat, cfg.g)), 0.0, rider_max_lean))
        lean_deg += float(np.clip(target_lean - lean_deg, -60.0 * cfg.dt, 60.0 * cfg.dt))
        top_kmh = max(top_kmh, plant.v * 3.6)

        dyn_aggression = rider_aggression * (0.97 if rider_caution_timer > 0.0 else 1.0)
        if rider_caution_timer > 0.0:
            rider_caution_timer -= cfg.dt

        throttle, brake = rid_mod.motogp_rider_step(
            plant.v, lean_deg, radius, mu_surf, dist_to_end, next_radius, next_mu,
            g=cfg.g, target_lean=target_lean, aggression=dyn_aggression
        )

        if rider_panic_timer > 0.0:
            rider_panic_timer -= cfg.dt
            throttle = min(throttle, 0.22)

        rpm = plant.update_gearbox()
        inp = SensorInput(plant.omega_f, plant.omega_r, plant.a_long, lean_deg, throttle, brake, rpm)
        pf, pr = ctrl.step(inp)

        rbw_sc = getattr(ctrl, "torque_mult", 1.0)
        eff_th = throttle * rbw_sc
        tgt_r = max((0.095 if is_wet else 0.145) * (1.0 - lean_deg / 59.0), 0.020 if is_wet else 0.022)

        vr = plant.omega_r * cfg.bike.rear.radius
        sr = abs(vr - plant.v) / max(plant.v, vr, 0.1)
        plant.last_sr = sr
        plant.last_th = eff_th

        if throttle > 0.2:
            slip_err_sq.append((sr - tgt_r) ** 2)

        ds = plant.v * cfg.dt
        base_wear_step = (0.0355 / total_length) * ds
        excess_slip = float(np.clip(sr - opt_slip, 0.0, 0.45))
        lean_stress = 1.0 + 0.65 * (lean_deg / 58.0)
        slip_wear_step = 0.0014 * (excess_slip ** 1.35) * lean_stress * (0.4 + 0.6 * eff_th) * cfg.dt
        lap_wear_added += base_wear_step + slip_wear_step

        safe_r = 0.18 * (mu_surf / 1.28) + 0.035
        if lean_deg > 25.0 and throttle > 0.1 and sr > safe_r:
            unstable_steps += 1
            if rider_panic_timer <= 0.0 and unstable_steps % 10 == 0:
                rider_panic_timer = 0.18
                rider_caution_timer = 0.8
                slide_catches += 1
                lap_wear_added += 0.00015

        if record_50hz and step_idx % 10 == 0:
            trace_50hz.append(
                f"{t:6.2f} | {seg_name[:26]:<26} | G{plant.current_gear} | {rpm:5.0f} | "
                f"{plant.v*3.6:5.1f} | {lean_deg:4.1f} | {throttle:4.2f}->{eff_th:4.2f} (mult {rbw_sc:4.2f}) | "
                f"Sr={sr:.3f} alpha={t_state['alpha_deg']:4.2f}deg T={t_state['temp']:4.1f}C"
            )

        plant.step(pf, pr, throttle=eff_th, lean_deg=lean_deg, rpm=rpm)
        s_dist += ds
        t += cfg.dt
        step_idx += 1

    rmse = float(np.sqrt(np.mean(slip_err_sq))) if slip_err_sq else 0.0
    return {
        "lap_time": t,
        "top_kmh": top_kmh,
        "rmse": rmse,
        "saves": slide_catches,
        "end_wear": min(0.995, current_wear + lap_wear_added),
        "avg_temp": float(np.mean(temp_samples)) if temp_samples else 92.0,
        "trace_50hz": trace_50hz,
    }
