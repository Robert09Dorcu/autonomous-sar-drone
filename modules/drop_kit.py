"""
modules/drop_kit.py — Simulare lasare trusa de prim ajutor
Coborare si urcare line cu rampa de altitudine.
"""
import time
from modules.hlc_flight import get_pos, get_yaw, Z_FLIGHT, SEND_RATE, hover_hold

DROP_Z       = 0.7   # m — FIX: 1.2 era prea mult, 0.5 intra sub harta
DROP_SPD     = 0.3   # m/s — viteza coborare/urcare lenta
HOVER_TIME   = 3.0   # s — timp simulare lasare trusa

def drop_kit(cf, target):
    """
    Coboară lin la DROP_Z, simulează lăsarea trusei, urcă lin la Z_FLIGHT.
    FIX: rampa de altitudine pentru a evita yo-yo si balanganeala.
    """
    tx, ty = target
    cmd = cf.commander
    yaw = get_yaw()

    # Hover activ 2.0s — drona trebuie sa fie complet stabilizata inainte sa coboare
    hover_hold(cf, 2.0)

    # Citeste pozitia reala — drona poate fi la EXPLORE_Z (1.8m) sau Z_FLIGHT (2.5m)
    time.sleep(0.3)
    real_x, real_y, real_z = get_pos()

    # Stabilizare inainte de a incepe coborarea
    hover_hold(cf, 1.0)

    # Coborare din altitudinea curenta reala (nu hardcodat Z_FLIGHT)
    # Functioneaza corect indiferent daca drona vine din explorare (1.8m) sau croaziera (2.5m)
    print(f"[DROP] Cobor lin de la {real_z:.1f}m la {DROP_Z}m...")
    steps_down = max(1, int(abs(real_z - DROP_Z) / DROP_SPD / SEND_RATE))
    for i in range(steps_down):
        z_current = real_z + (DROP_Z - real_z) * (i / steps_down)
        cmd.send_position_setpoint(real_x, real_y, z_current, yaw)
        time.sleep(SEND_RATE)

    # Stabilizare la DROP_Z inainte de lasare
    print(f"[DROP] Stabilizare la {DROP_Z}m...")
    for _ in range(int(1.0 / SEND_RATE)):
        cmd.send_position_setpoint(real_x, real_y, DROP_Z, yaw)
        time.sleep(SEND_RATE)

    # Simulare lasare trusa
    print(f"[DROP] Lasare trusa ({HOVER_TIME}s)...")
    for _ in range(int(HOVER_TIME / SEND_RATE)):
        cmd.send_position_setpoint(real_x, real_y, DROP_Z, yaw)
        time.sleep(SEND_RATE)

    # FIX: urcare cu rampa lenta pentru a evita balanganeala
    print(f"[DROP] Urc lin la {Z_FLIGHT}m...")
    steps_up = int((Z_FLIGHT - DROP_Z) / DROP_SPD / SEND_RATE)
    for i in range(steps_up):
        z_current = DROP_Z + (Z_FLIGHT - DROP_Z) * (i / steps_up)
        cmd.send_position_setpoint(real_x, real_y, z_current, yaw)
        time.sleep(SEND_RATE)

    # FIX: stabilizare lunga dupa urcare pentru a elimina oscillatii
    print("[DROP] Stabilizare dupa urcare...")
    for _ in range(int(2.5 / SEND_RATE)):
        cmd.send_position_setpoint(real_x, real_y, Z_FLIGHT, yaw)
        time.sleep(SEND_RATE)

    # Stabilizare finala dupa urcare
    hover_hold(cf, 1.0)

    print("[DROP] Trusa lasata cu succes.")
