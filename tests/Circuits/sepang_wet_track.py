import numpy as np

def build_sepang_wet_circuit():
    return [
        ("Sepang Pit Straight (Damp)", 920.0, np.inf, 0.85),
        ("Turn 1-2 Tight Hairpin (Wet)", 210.0, 45.0, 0.62),
        ("Run to Turn 4 (Standing Water)", 540.0, np.inf, 0.72),
        ("Turn 4 90-Deg Right (Low Grip)", 160.0, 50.0, 0.60),
        ("Turn 5-6 Fast Esses (Damp)", 420.0, 135.0, 0.78),
        ("Turn 7-8 Double Right (Wet Patch)", 260.0, 68.0, 0.58),
        ("Turn 9 Hairpin (Slippery)", 170.0, 44.0, 0.60),
        ("Run to Turn 12", 480.0, np.inf, 0.80),
        ("Turn 12-13 Fast Sweeper", 340.0, 145.0, 0.76),
        ("Turn 14 Hard Braking (Wet)", 180.0, 48.0, 0.62),
        ("Back Straight (Damp Tarmac)", 880.0, np.inf, 0.85),
        ("Turn 15 Final Hairpin (Wet)", 180.0, 46.0, 0.60),
        ("Main Straight Finish", 803.0, np.inf, 0.85),
    ]
