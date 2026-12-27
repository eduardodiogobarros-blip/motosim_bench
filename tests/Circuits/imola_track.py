import numpy as np

def build_imola_circuit():
    """Returns list of (name, length_m, radius_m, mu_surface) segments for Imola."""
    return [
        ("Main Straight (High-Grip Tarmac)", 620.0, np.inf, 1.42),
        ("Tamburello Entry (315 km/h Braking)", 140.0, 125.0, 1.38),
        ("Tamburello Chicane Exit (Kerb/Paint)", 160.0, 95.0, 1.15),
        ("Run to Villeneuve (Full Throttle)", 380.0, np.inf, 1.40),
        ("Variante Villeneuve (Fast Chicane)", 150.0, 78.0, 1.32),
        ("Tosa Approach (Downhill Braking)", 240.0, np.inf, 1.38),
        ("Tosa Hairpin (Polished Apex)", 140.0, 48.0, 1.25),
        ("Uphill to Piratella (Coarse Tarmac)", 450.0, np.inf, 1.44),
        ("Piratella Left-Hander (60 deg Lean)", 180.0, 115.0, 1.40),
        ("Drop to Acque Minerali (Shaded)", 320.0, np.inf, 1.35),
        ("Acque Minerali (Damp/Low-Grip Patch)", 210.0, 52.0, 0.78),
        ("Climb to Variante Alta (Dry Grip)", 430.0, np.inf, 1.42),
        ("Variante Alta Chicane (Aggressive Kerb)", 140.0, 58.0, 1.12),
        ("Downhill to Rivazza (290 km/h Sweep)", 470.0, 240.0, 1.36),
        ("Rivazza 1 (Heavy Downhill Braking)", 160.0, 62.0, 1.32),
        ("Rivazza 2 (Exit onto Main Straight)", 170.0, 82.0, 1.36),
        ("Start/Finish Straight", 459.0, np.inf, 1.42),
    ]

