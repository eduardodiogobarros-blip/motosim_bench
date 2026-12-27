import numpy as np

def corner_threshold_speed(radius: float, mu_surf: float, g: float = 9.81) -> float:
    """Computes physical apex speed threshold limited by tyre lateral mu and 61 deg lean."""
    if not np.isfinite(radius):
        wet_factor = float(np.sqrt(np.clip(mu_surf / 1.35, 0.35, 1.0)))
        return 96.0 * wet_factor
    max_lat_g = min(mu_surf * 0.96, np.tan(np.radians(61.0)))
    return float(np.sqrt(radius * g * max_lat_g))


def get_segment(track, s_dist: float):
    acc = 0.0
    for i, (name, length, radius, mu) in enumerate(track):
        if s_dist < acc + length:
            dist_to_end = (acc + length) - s_dist
            next_seg = track[(i + 1) % len(track)]
            return name, radius, mu, dist_to_end, next_seg[2], next_seg[3]
        acc += length
    last = track[-1]
    return last[0], last[2], last[3], 100.0, track[0][2], track[0][3]


def motogp_rider_step(v: float, lean_deg: float, radius: float, mu_surf: float,
                      dist_to_end: float, next_radius: float, next_mu: float,
                      g: float = 9.81, target_lean: float | None = None, aggression: float = 1.0):
    if radius > 500.0:
        v_curr = 120.0
    else:
        v_curr = corner_threshold_speed(radius, mu_surf, g)

    if next_radius > 500.0:
        v_next = 120.0
    else:
        v_next = corner_threshold_speed(next_radius, next_mu, g)

    # 1. Upcoming corner braking check
    if v > v_next + 0.5:
        lat_g = g * np.tan(np.radians(abs(lean_deg)))
        max_g = max(mu_surf, 0.45) * g
        long_g_budget = np.sqrt(max(1.5, max_g**2 - lat_g**2))
        dec_cap = min(13.2 if abs(lean_deg) < 10.0 else 8.5, 0.92 * long_g_budget)
        d_req = (v**2 - v_next**2) / (2.0 * dec_cap)
        if dist_to_end <= d_req + 6.0:
            urgency = np.clip((d_req + 6.0 - dist_to_end) / 14.0, 0.25, 1.0)
            return 0.0, float(urgency)

    # 2. Current corner entry overspeed braking check
    if radius <= 500.0 and v > v_curr + 0.6:
        lat_g = g * np.tan(np.radians(abs(lean_deg)))
        max_g = max(mu_surf, 0.45) * g
        long_g_budget = np.sqrt(max(1.5, max_g**2 - lat_g**2))
        dec_cap = min(12.5 if abs(lean_deg) < 12.0 else 7.5, 0.90 * long_g_budget)
        urgency = np.clip((v - v_curr) / (dec_cap * 0.35), 0.15, 0.95)
        return 0.0, float(urgency)

    # Inside corner: standard Kamm-circle throttle model agnostic to controller
    t_lean = lean_deg if target_lean is None else target_lean
    th_cmd = standard_corner_throttle(v, v_curr, lean_deg, t_lean, mu_surf, dist_to_end, g, aggression)
    return th_cmd, 0.0


def standard_corner_throttle(
    v: float,
    v_apex: float,
    lean_deg: float,
    target_lean: float,
    mu_surf: float,
    dist_to_end: float = 100.0,
    g: float = 9.81,
    aggression: float = 1.0,
) -> float:
    """
    Modelo padrão de acelerador em curva (0.0 a 1.0) agnóstico ao controlador:
    - Modulação proporcional suave no ápice para manter v_apex sem acionar travagem
    - Abertura progressiva apenas na fase real de levantamento (pick-up) ou nos últimos 12m
    - Escalonamento físico pelo Círculo de Kamm
    """
    lat_g = g * np.tan(np.radians(abs(lean_deg)))
    avail_mu = max(mu_surf, 0.40)
    lat_utilization = np.clip(lat_g / (avail_mu * g), 0.0, 0.98)
    long_budget_ratio = float(np.sqrt(max(0.01, 1.0 - lat_utilization ** 2)))

    is_picking_up = abs(target_lean) < abs(lean_deg) - 0.5
    # Antecipação realista apenas nos últimos 12 metros da curva (transição de saída)
    exit_anticipation = float(np.clip((12.0 - dist_to_end) / 12.0, 0.0, 1.0))

    if is_picking_up or exit_anticipation > 0.1:
        # Fase de saída / levantamento da mota: abre progressivamente conforme liberta inclinação
        exit_progress = max(long_budget_ratio ** 0.65, exit_anticipation * 0.75)
        base_demand = 0.22 + 0.78 * exit_progress
    else:
        # Fase de ápice (inclinado): modulador proporcional suave limitado para não disparar overspeed
        v_err = v_apex - v
        maintenance_throttle = 0.07 + 0.08 * long_budget_ratio
        base_demand = np.clip(maintenance_throttle + 0.16 * v_err, 0.0, 0.35 + 0.65 * long_budget_ratio)

    return float(np.clip(base_demand * aggression, 0.0, 1.0))


