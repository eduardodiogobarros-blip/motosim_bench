import numpy as np

class CombinedTyreThermalModel:
    """
    Analytical Motorcycle Pacejka Magic Formula (B, C, D, E) + Camber Thrust + Thermal Window.
    Parameterized for 200/65-R17 WorldSBK Rear Racing Slick (Cossalter / Padova literature range).
    """
    def __init__(self, t_init: float = 86.0, t_amb: float = 28.0):
        self.temp = t_init
        self.t_amb = t_amb
        self.t_opt = 92.0

        # Published 17-inch SBK rear slick Pacejka shape parameters
        self.Bx = 11.8   # Longitudinal stiffness factor
        self.Cx = 1.68   # Longitudinal shape factor (controls peak-to-slide ratio)
        self.Ex = 0.35   # Longitudinal curvature factor (sharpness of post-peak drop-off)

        self.By = 9.4    # Lateral stiffness factor
        self.Cy = 1.55   # Lateral shape factor
        self.Ey = 0.20   # Lateral curvature factor
        self.C_gamma = 0.92  # Camber stiffness factor (rad^-1)

    @staticmethod
    def _magic_formula(x: float, B: float, C: float, D: float, E: float) -> float:
        bx = B * x
        return float(D * np.sin(C * np.arctan(bx - E * (bx - np.arctan(bx)))))

    def step(
        self,
        dt: float,
        v_ms: float,
        slip_r: float,
        lean_deg: float,
        throttle_eff: float,
        wear: float,
    ) -> dict:
        v_safe = max(v_ms, 5.0)
        gamma = float(np.radians(min(abs(lean_deg), 60.0)))  # Camber / lean angle (rad)

        # 1. Wear shifts stiffness (B) and peak friction (D) realistically
        wear_stiff_mult = 1.0 - 0.14 * wear
        Bx_eff = self.Bx * wear_stiff_mult
        By_eff = self.By * wear_stiff_mult

        # 2. Lateral force balance: Camber thrust F_y_gamma relieves lateral slip angle alpha
        lat_g_req = float(np.tan(gamma))
        camber_mu = self.C_gamma * float(np.sin(gamma)) * (1.0 - 0.08 * wear)
        net_lat_mu_req = max(0.0, lat_g_req - camber_mu)

        # Invert linear lateral stiffness to obtain required lateral slip angle alpha (rad)
        Cy_Dy = By_eff * self.Cy * (1.38 * (1.0 - 0.12 * wear))
        alpha_rad = float(np.clip(net_lat_mu_req / max(Cy_Dy, 2.0), 0.0, 0.22))
        alpha_deg = float(np.degrees(alpha_rad))

        # 3. Pure longitudinal Pacejka normalized output (0.0 -> 1.0)
        s_abs = float(np.clip(abs(slip_r), 0.0, 0.60))
        mu_x_pure = self._magic_formula(s_abs, Bx_eff, self.Cx, 1.0, self.Ex)

        # 4. Combined-slip weighting function G_x_alpha (Pacejka combined slip reduction)
        B_xa = 11.5 * float(np.cos(np.arctan(6.0 * s_abs)))
        G_xa = float(np.cos(np.arctan(B_xa * alpha_rad)))
        long_capacity = float(np.clip(G_xa * (0.88 + 0.12 * mu_x_pure), 0.42, 1.0))

        # 5. Balanced carcass thermal energy balance (86C warmers -> 91-96C optimal -> ~108C sliding)
        combined_scrub = float(np.hypot(s_abs / 0.115, alpha_rad / 0.12))
        rolling_heat = 2.2 + 0.085 * v_safe
        camber_flex_heat = 3.8 * (np.sin(gamma) ** 2) * (v_safe / 45.0)
        scrub_heat = 8.5 * (min(combined_scrub, 1.8) ** 1.3) * (0.3 + 0.7 * throttle_eff)
        cooling = 0.076 * (1.0 + 0.022 * v_safe) * (self.temp - self.t_amb)

        self.temp = float(np.clip(self.temp + (rolling_heat + camber_flex_heat + scrub_heat - cooling) * dt, 70.0, 125.0))

        # Gaussian optimal thermal window centered at 92C (bounded 0.94 -> 1.00)
        thermal_eff = float(0.94 + 0.06 * np.exp(-((self.temp - self.t_opt) ** 2) / (2.0 * (16.0 ** 2))))

        return {
            "temp": self.temp,
            "alpha_deg": alpha_deg,
            "combined_slip": combined_scrub,
            "thermal_eff": thermal_eff,
            "kamm_long_avail": long_capacity,
        }
