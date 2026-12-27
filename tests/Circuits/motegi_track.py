import numpy as np

def build_motegi_circuit():
    return [
        ("Motegi Main Straight", 680.0, np.inf, 1.40),
        ("Turn 1-2 Double Right", 190.0, 62.0, 1.36),
        ("Run to Turn 3", 380.0, np.inf, 1.40),
        ("Turn 3-4 Hard Braking & Exit", 180.0, 52.0, 1.34),
        ("Turn 5 90-Deg Corner", 140.0, 48.0, 1.32),
        ("Run to Turn 7", 450.0, np.inf, 1.40),
        ("Turn 7-8 S-Curve", 220.0, 78.0, 1.36),
        ("Turn 10 Hairpin Entry", 160.0, 42.0, 1.30),
        ("Downhill Back Straight (310 km/h)", 760.0, np.inf, 1.42),
        ("90-Deg Corner (Extreme Braking)", 150.0, 40.0, 1.32),
        ("Victory Corner Chicane", 240.0, 54.0, 1.34),
        ("Final Straight", 451.0, np.inf, 1.40),
    ]
