import numpy as np

def build_portimao_circuit():
    return [
        ("Algarve Main Straight", 960.0, np.inf, 1.42),
        ("Turn 1 Primeira (Heavy Braking)", 150.0, 68.0, 1.38),
        ("Turn 3 Hairpin", 140.0, 46.0, 1.32),
        ("Run to Turn 5", 420.0, np.inf, 1.40),
        ("Turn 5 Torre VIP (Downhill Hairpin)", 150.0, 44.0, 1.30),
        ("Climb to Turn 8", 480.0, np.inf, 1.42),
        ("Turn 8-9 Blind Crest Sweeper", 240.0, 110.0, 1.34),
        ("Turn 10-11 Double Apex", 260.0, 74.0, 1.36),
        ("Back Straight to Turn 13", 520.0, np.inf, 1.42),
        ("Turn 13-14 Technical Complex", 290.0, 56.0, 1.32),
        ("Turn 15 Galp (Fast Long Right)", 420.0, 165.0, 1.40),
        ("Final Straight Exit", 562.0, np.inf, 1.42),
    ]
