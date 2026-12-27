import numpy as np
from core_types import SensorInput, SystemConfig

class ProductionSBKController:
    """Paddock-Spec WorldSBK ECU (6-axis IMU + PID/Slip-Rate Ignition Retard + Active EBC, fixed maps)."""
    def __init__(self, cfg: SystemConfig, mode: str = "race", tc_level: int = 3):
        self.cfg = cfg
        self.mode = mode
        self.tc_level = int(np.clip(tc_level, 1, 8))
        self.set_tc_level(self.tc_level)
        self.torque_mult = 1.0
        self.p_front = 0.0
        self.p_rear = 0.0
        self.int_r = 0.0
        self.prev_slip_r = 0.0

    def _effective_radii(self, lean_deg: float) -> tuple[float, float]:
        rad = np.radians(min(abs(lean_deg), 62.0))
        sin2 = float(np.sin(rad) ** 2)
        r_front = self.cfg.bike.front.radius * (1.0 - 0.034 * sin2)
        r_rear = self.cfg.bike.rear.radius * (1.0 - 0.052 * sin2)
        return r_front, r_rear


    def set_tc_level(self, level: int):
        self.tc_level = int(np.clip(level, 1, 8))
        self._level_slip_scale = 1.18 - 0.08 * (self.tc_level - 1)
        self._level_gain_scale = 0.78 + 0.095 * (self.tc_level - 1)

    def step(self, s: SensorInput):
        c = self.cfg
        r_f_eff, r_r_eff = self._effective_radii(s.lean_deg)
        vf = s.omega_front * r_f_eff
        vr = s.omega_rear * r_r_eff
        v_est = max(vf, vr, 0.1)

        # No front ABS per FIM WorldSBK regulations
        dem_f = s.brake * c.bike.front.max_pressure
        dem_r = s.brake * c.bike.rear.max_pressure
        cmd_f = dem_f

        # Paddock fixed lean-angle slip target map (tuned for fresh tarmac, no online AI grip adaptation)
        base_slip = 0.095 if self.mode == "wet" else 0.145
        lean_factor = max(0.0, 1.0 - (abs(s.lean_deg) / 59.0) ** 1.25)
        tgt = max(base_slip * lean_factor, 0.020 if self.mode == "wet" else 0.026)

        if s.brake > 0.02:
            # Active Paddock EBC: prevents rear wheel hop/lockup during heavy downshifts
            neg_slip = float(np.clip((vf - vr) / max(vf, 0.1), 0.0, 1.0))
            ebc_tgt = 0.055 if self.mode == "wet" else 0.080
            if neg_slip > ebc_tgt:
                cmd_r = float(np.clip(dem_r - 35.0 * (neg_slip - ebc_tgt), 0.0, dem_r))
            else:
                cmd_r = dem_r
            self.int_r = 0.0
            self.prev_slip_r = 0.0
            self.torque_mult = 1.0
        elif s.throttle > 0.02 and v_est > c.min_speed:
            slip_r = float(np.clip((vr - v_est) / max(vr, 0.1), 0.0, 1.0))
            d_slip = (slip_r - self.prev_slip_r) / max(c.dt, 1e-4)
            self.prev_slip_r = slip_r

            err = slip_r - tgt
            # Bidirectional integrator with anti-windup so exits are not bogged down
            self.int_r = float(np.clip(self.int_r + err * c.dt, -0.02, 0.08))

            # PID + Slip-rate (ignition retard + RbW butterfly trim)
            kp = 7.2 if self.mode == "wet" else 6.0
            ki = 16.0 if self.mode == "wet" else 14.0
            kd = 0.16 if self.mode == "wet" else 0.12

            control_effort = kp * err + ki * self.int_r + kd * max(0.0, d_slip)
            if control_effort > 0.0:
                target_mult = float(np.clip(1.0 - control_effort, 0.28, 1.0))
                # Light rear brake intervention only on severe overspeed spikes
                cmd_r = float(np.clip(28.0 * max(0.0, err - 0.02), 0.0, 1.8))
            else:
                target_mult = 1.0
                cmd_r = 0.0

            # Fast ignition retard cut (4 ms) + clean paddock recovery (14 ms)
            tau = 0.004 if target_mult < self.torque_mult else 0.014
            self.torque_mult += float(np.clip(target_mult - self.torque_mult, -c.dt / tau, c.dt / tau))
        else:
            cmd_r = 0.0
            self.prev_slip_r = 0.0
            self.torque_mult = 1.0

        tau_b = 0.012
        self.p_front += float(np.clip(cmd_f - self.p_front, -c.dt / tau_b, c.dt / tau_b))
        self.p_rear += float(np.clip(cmd_r - self.p_rear, -c.dt / tau_b, c.dt / tau_b))
        return self.p_front, self.p_rear

