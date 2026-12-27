import numpy as np
from core_types import SensorInput, SystemConfig
from core_types import TorqueMap

_DUCATI_MAP = TorqueMap()

def tyre_mu(slip: float, mu_peak: float = 1.40, slip_peak: float = 0.13) -> float:
    s = abs(slip)
    if s < 1e-6:
        return 0.0
    B = 10.5 / (slip_peak / 0.13)
    C, D, E = 1.85, mu_peak, 0.95
    x = B * s
    return float(D * np.sin(C * np.arctan(x - E * (x - np.arctan(x)))))

class MotorcyclePlant:
    def __init__(self, cfg: SystemConfig, v0: float = 30.0, mu_peak: float = 1.40):
        self.cfg = cfg
        self.v = v0
        self.omega_f = v0 / cfg.bike.front.radius
        self.omega_r = v0 / cfg.bike.rear.radius
        self.a_long = 0.0
        self.mu_peak = mu_peak
        self.slip_peak = 0.13 if mu_peak > 1.0 else (0.10 if mu_peak > 0.65 else 0.08)
        self.eff_slip_f = 0.0
        self.eff_slip_r = 0.0
        self.sigma_f = 0.20
        self.sigma_r = 0.26
        self.engine_load = 0.0
        self.prev_th_cmd = 0.0
        self.spark_cut_lag_timer = 0.0
        self.pitch_unload = 0.0

        # 6-speed gearbox state (0-indexed: 0=1st gear ... 5=6th gear)
        self.gear_idx = 0
        self.rpm = 6000.0
        self._init_gear()

    def _init_gear(self):
        ratios = self.cfg.bike.gear_ratios
        for idx, r in enumerate(ratios):
            rpm_cand = self.omega_r * r * 60.0 / (2.0 * np.pi)
            self.gear_idx = idx
            if rpm_cand <= self.cfg.bike.upshift_rpm:
                break
        self.rpm = float(np.clip(self.omega_r * ratios[self.gear_idx] * 60.0 / (2.0 * np.pi), 4000.0, 16000.0))

    @property
    def current_gear(self) -> int:
        return self.gear_idx + 1

    @property
    def current_ratio(self) -> float:
        return self.cfg.bike.gear_ratios[self.gear_idx]

    def update_gearbox(self) -> float:
        """Updates seamless 6-speed gearbox based on rear wheel speed and engine RPM."""
        b = self.cfg.bike
        ratios = b.gear_ratios
        raw_rpm = self.omega_r * ratios[self.gear_idx] * 60.0 / (2.0 * np.pi)

        if raw_rpm > b.upshift_rpm and self.gear_idx < len(ratios) - 1:
            self.gear_idx += 1
            raw_rpm = self.omega_r * ratios[self.gear_idx] * 60.0 / (2.0 * np.pi)
        elif raw_rpm < b.downshift_rpm and self.gear_idx > 0:
            next_rpm = self.omega_r * ratios[self.gear_idx - 1] * 60.0 / (2.0 * np.pi)
            if next_rpm < b.upshift_rpm - 400.0:
                self.gear_idx -= 1
                raw_rpm = next_rpm

        self.rpm = float(np.clip(raw_rpm, 4000.0, 16000.0))
        return self.rpm

    def step(self, p_front: float, p_rear: float, throttle: float, lean_deg: float, rpm: float | None = None):
        b, dt, g = self.cfg.bike, self.cfg.dt, self.cfg.g
        cur_rpm = self.update_gearbox() if rpm is None else rpm
        ratio = self.current_ratio

        q_dyn = 0.5 * 1.225 * (self.v ** 2)
        F_drag = 0.35 * q_dyn
        F_down = 0.22 * q_dyn

        eff_mu_peak = self.mu_peak * max(0.35, np.cos(np.radians(lean_deg * 0.85)))
        W_total = b.mass * g + F_down
        dN = (b.mass * self.a_long * b.cg_height) / b.wheelbase
        N_f = max(0.52 * W_total - dN, 0.08 * W_total)
        N_r = max(0.48 * W_total + dN, 0.08 * W_total)

        vf = self.omega_f * b.front.radius
        vr = self.omega_r * b.rear.radius

        th_cmd = float(np.clip(throttle, 0.0, 1.0))
        d_th_rate = (th_cmd - self.prev_th_cmd) / dt
        self.prev_th_cmd = th_cmd

        # Detect abrupt ignition/fuel chop (Baseline PID) vs smooth Ride-by-Wire modulation
        if d_th_rate < -12.0 and th_cmd < 0.65:
            self.spark_cut_lag_timer = 0.130  # 130ms combustion pressure recovery lag
            self.pitch_unload = min(0.22, self.pitch_unload + 0.08)

        if self.spark_cut_lag_timer > 0.0:
            self.spark_cut_lag_timer -= dt
            tau_eng = 0.085  # sluggish combustion recovery after spark chop
        else:
            tau_eng = 0.012 if self.engine_load > 0.20 else 0.038

        self.pitch_unload = max(0.0, self.pitch_unload - dt * 0.65)
        N_r = N_r * (1.0 - self.pitch_unload)

        self.engine_load += (dt / (tau_eng + dt)) * (th_cmd - self.engine_load)
        eff_th = float(self.engine_load)

        kin_slip_f = np.clip((self.v - vf) / max(self.v, 0.1), 0.0, 1.0)
        if eff_th > 0.02 and vr >= self.v:
            kin_slip_r = np.clip((vr - self.v) / max(vr, 0.1), 0.0, 1.0)
            drive_mode = True
        else:
            kin_slip_r = np.clip((self.v - vr) / max(self.v, 0.1), 0.0, 1.0)
            drive_mode = False

        v_rel = max(self.v, 2.0)
        self.eff_slip_f += (v_rel / self.sigma_f) * (kin_slip_f - self.eff_slip_f) * dt
        self.eff_slip_r += (v_rel / self.sigma_r) * (kin_slip_r - self.eff_slip_r) * dt
        self.eff_slip_f = float(np.clip(self.eff_slip_f, 0.0, 1.0))
        self.eff_slip_r = float(np.clip(self.eff_slip_r, 0.0, 1.0))

        Fx_f = -tyre_mu(self.eff_slip_f, eff_mu_peak, self.slip_peak) * N_f if self.v > 0.05 else 0.0
        if drive_mode:
            Fx_r = tyre_mu(self.eff_slip_r, eff_mu_peak, self.slip_peak) * N_r
        else:
            Fx_r = -tyre_mu(self.eff_slip_r, eff_mu_peak, self.slip_peak) * N_r if self.v > 0.05 else 0.0

        self.a_long = (Fx_f + Fx_r - F_drag) / b.mass
        self.v = max(self.v + self.a_long * dt, 0.0)

        T_brake_f = p_front * b.front.brake_gain
        T_brake_r = p_rear * b.rear.brake_gain

        # Rev limiter soft-cut above 16,350 rpm
        rev_cut = float(np.clip((16000.0 - cur_rpm) / 150.0, 0.0, 1.0)) if cur_rpm > 15850.0 else 1.0
        if eff_th >= 0.05:
            T_engine = eff_th * _DUCATI_MAP.at(cur_rpm) * rev_cut
        else:
            eb_frac = (0.05 - eff_th) / 0.05
            T_engine = -eb_frac * _DUCATI_MAP.engine_brake_at(cur_rpm)
        T_drive_r = T_engine * ratio

        alpha_f = (-Fx_f * b.front.radius - T_brake_f) / b.front.inertia
        alpha_r = (-Fx_r * b.rear.radius + T_drive_r - T_brake_r) / b.rear.inertia

        self.omega_f = max(self.omega_f + alpha_f * dt, 0.0)
        self.omega_r = max(self.omega_r + alpha_r * dt, 0.0)

