import numpy as np
from core_types import SensorInput, SystemConfig

class ProductionSBKController:
    """Mid-Tier Production 1000cc Sportbike IMU Traction Control Model.

    Models a typical street/trackday production superbike ECU:
    - Conservative safety-first target slip thresholds (~6.5% upright, dropping steeply with lean)
    - Noticeable sensor/CAN filtering lag (22 ms) and heavy ignition/throttle chop (down to 12% torque)
    - Slow torque recovery (115 ms) causing palpable corner-exit bogging vs. a WorldSBK race ECU
    - Fixed passive engine brake map without closed-loop negative-slip regulation
    """

    def __init__(self, cfg=None, mode="race"):
        self.cfg = cfg or SystemConfig()
        self.mode = mode
        self.p_front = 0.0
        self.p_rear = 0.0
        self.v_ref = 0.0
        self.torque_mult = 1.0
        self.integral_err = 0.0
        self.prev_sr = 0.0

    def step(self, inp):
        dt = self.cfg.dt
        lean_rad = np.radians(np.clip(inp.lean_deg, 0.0, 60.0))

        # Approximate street-tire profile correction (less accurate than WSBK slick calibration)
        rf = self.cfg.bike.front.radius * (1.0 - 0.020 * (np.sin(lean_rad) ** 2))
        rr = self.cfg.bike.rear.radius * (1.0 - 0.032 * (np.sin(lean_rad) ** 2))

        vf = inp.omega_front * rf
        vr = inp.omega_rear * rr

        if self.v_ref <= 1.0:
            self.v_ref = max(vf, vr, 1.0)
        else:
            v_kin = max(0.0, self.v_ref + inp.a_long * dt)
            self.v_ref = 0.55 * vf + 0.45 * v_kin

        # Conservative street/trackday slip ceiling (intervenes well before the 12% WSBK peak)
        base_slip = 0.045 if self.mode == "wet" else 0.068
        target_r = max(base_slip * (1.0 - inp.lean_deg / 48.0), 0.010)

        sr = max(0.0, (vr - self.v_ref) / max(self.v_ref, 3.0))
        sr_dot = (sr - self.prev_sr) / dt
        self.prev_sr = sr

        # Front brake pass-through
        pf_cmd = inp.brake * (10.0 if self.mode == "wet" else 13.0)

        # Basic passive EBC (no closed-loop negative slip control)
        pr_cmd = 0.0
        if inp.brake > 0.15 and inp.throttle < 0.05:
            pr_cmd = 1.0 if self.mode == "wet" else 1.5

        # Heavy safety-oriented PI + rate power cut + slow recovery (exit bogging)
        err = sr - target_r
        if inp.throttle > 0.10 and err > 0.0:
            self.integral_err = float(np.clip(self.integral_err + err * dt, 0.0, 0.15))
            cut = 6.8 * err + 11.0 * self.integral_err + 0.22 * max(0.0, sr_dot)
            desired_mult = float(np.clip(1.0 - cut, 0.10 if self.mode == "wet" else 0.14, 1.0))
        else:
            self.integral_err = max(0.0, self.integral_err - 0.18 * dt)
            desired_mult = 1.0

        # Fast cut (12 ms), slow street-ECU recovery (115 ms)
        tau = 0.012 if desired_mult < self.torque_mult else 0.115
        self.torque_mult += (dt / (tau + dt)) * (desired_mult - self.torque_mult)

        self.p_front += (dt / (0.022 + dt)) * (pf_cmd - self.p_front)
        self.p_rear += (dt / (0.022 + dt)) * (pr_cmd - self.p_rear)
        return self.p_front, self.p_rear
