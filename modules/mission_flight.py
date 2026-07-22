"""
modules/mission_flight.py — Zbor fluid pe waypoints Theta*
Drona urmeaza traseul planificat fara opriri la fiecare waypoint.
Foloseste tehnica lookahead: bifam un waypoint cand suntem la <LOOKAHEAD metri de el.
"""
import math
import time
from modules.hlc_flight import get_pos, get_yaw, Z_FLIGHT, SEND_RATE, ARRIVE_TOL

# ── Constante ────────────────────────────────────────────────────────────────
ARRIVE_TOL   = 0.8   # m — override: mai permisiv fata de 0.4 din hlc_flight (eroare Kalman)
LOOKAHEAD    = 1.5   # m — distanta la care bifam un waypoint si trecem la urmatorul
MAX_SEG_LEN  = 8.0   # m — distanta maxima intre waypoints (inseram intermediare daca e mai mare)
CRUISE_SPD   = 3.0   # m/s — viteza croaziera pe traseu Theta*
DECEL_DIST   = 3.0   # m — distanta la care incepem decelerarea spre destinatie finala

# ── Utilitare ────────────────────────────────────────────────────────────────

def _insert_intermediate_waypoints(path, max_seg=MAX_SEG_LEN):
    """
    Daca distanta dintre doua waypoints consecutive e mai mare decat max_seg,
    insereaza puncte intermediare la fiecare max_seg metri.
    Asigura ca drona are puncte de corectie pe segmente lungi.
    """
    result = [path[0]]
    for i in range(1, len(path)):
        p0 = path[i-1]
        p1 = path[i]
        dist = math.hypot(p1[0]-p0[0], p1[1]-p0[1])
        if dist > max_seg:
            n_inter = int(dist / max_seg)
            for j in range(1, n_inter + 1):
                t = j / (n_inter + 1)
                ix = p0[0] + t * (p1[0] - p0[0])
                iy = p0[1] + t * (p1[1] - p0[1])
                result.append((ix, iy))
        result.append(p1)
    return result

def _calc_yaw_to(x1, y1, x2, y2):
    """Calculeaza unghiul de orientare spre destinatie."""
    return math.degrees(math.atan2(y2 - y1, x2 - x1))

# ── Zbor fluid pe waypoints ───────────────────────────────────────────────────

def fly_waypoints(cf, path, final_hover=True):
    """
    Zboara fluid pe lista de waypoints folosind tehnica lookahead.
    Drona nu se opreste la fiecare waypoint — bifeaza si continua.

    Args:
        cf:          obiectul Crazyflie
        path:        lista de (x, y) waypoints din Theta*
        final_hover: daca True, hover stabil la destinatia finala

    Returns:
        True daca a ajuns la destinatie, False la timeout
    """
    if not path or len(path) < 2:
        print("[MISSION] Traseu invalid sau prea scurt.")
        return False

    # Insereaza puncte intermediare pe segmente lungi
    path = _insert_intermediate_waypoints(path)
    cmd  = cf.commander

    print(f"[MISSION] Zbor pe {len(path)} waypoints...")

    # Calculeaza yaw initial spre primul waypoint
    x, y, _ = get_pos()
    yaw = _calc_yaw_to(x, y, path[1][0], path[1][1])

    waypoints = list(path)
    goal = waypoints[-1]
    t_start = time.time()

    # Timeout: distanta totala / viteza minima + buffer
    total_dist = sum(
        math.hypot(waypoints[i+1][0]-waypoints[i][0], waypoints[i+1][1]-waypoints[i][1])
        for i in range(len(waypoints)-1)
    )
    timeout = total_dist / 0.15 + 90.0

    current_idx = 0

    while True:
        x, y, _ = get_pos()

        dist_goal = math.hypot(goal[0] - x, goal[1] - y)
        if dist_goal < ARRIVE_TOL:
            print(f"[MISSION] Destinatie atinsa. Eroare: {dist_goal:.2f}m")
            break

        if time.time() - t_start > timeout:
            print(f"[MISSION] Timeout. Distanta ramasa: {dist_goal:.2f}m")
            return False

        # Lookahead: bifeaza waypoints apropiate si treci la urmatorul
        while current_idx < len(waypoints) - 1:
            wp = waypoints[current_idx]
            dist_wp = math.hypot(wp[0] - x, wp[1] - y)
            if dist_wp < LOOKAHEAD:
                current_idx += 1
                if current_idx < len(waypoints):
                    next_wp = waypoints[current_idx]
                    new_yaw = _calc_yaw_to(x, y, next_wp[0], next_wp[1])
                    # FIX: rotatie graduala, max 3 grade per pas
                    diff = new_yaw - yaw
                    while diff > 180: diff -= 360
                    while diff < -180: diff += 360
                    if abs(diff) > 2.0:
                        yaw += math.copysign(2.0, diff)
            else:
                break

        target = waypoints[min(current_idx, len(waypoints)-1)]

        # Decelerare progresiva aproape de destinatia finala
        decel_factor = min(1.0, dist_goal / DECEL_DIST)
        speed = max(decel_factor, 0.2)

        tx, ty = target
        dist_target = math.hypot(tx - x, ty - y)
        if dist_target > 0.1:
            # Muta target-ul interpolat cu CRUISE_SPD m/s spre waypoint
            step = CRUISE_SPD * speed * SEND_RATE * 10
            ratio = min(step / dist_target, 1.0)
            ix = x + (tx - x) * ratio
            iy = y + (ty - y) * ratio
        else:
            ix, iy = tx, ty

        cmd.send_position_setpoint(ix, iy, Z_FLIGHT, yaw)
        time.sleep(SEND_RATE)

    # Hover stabil la destinatie
    if final_hover:
        print("[MISSION] Stabilizare la destinatie...")
        time.sleep(0.3)
        fx, fy, _ = get_pos()
        for _ in range(int(1.5 / SEND_RATE)):
            cmd.send_position_setpoint(fx, fy, Z_FLIGHT, yaw)
            time.sleep(SEND_RATE)

    return True

# ── Test standalone ──────────────────────────────────────────────────────────

if __name__ == '__main__':
    import random
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    from modules.hlc_flight import connect, disconnect, takeoff, land, get_cf
    from modules.map_builder import build_grid
    from modules.theta_star import theta_star

    START   = (-15.0, 0.0)
    TARGET  = (22.0, 40.0)   # V4 — test simplu un singur punct

    print("=" * 55)
    print("TEST mission_flight: Spawn → V4 pe traseu Theta*")
    print(f"  Start  = {START}")
    print(f"  Target = {TARGET}")
    print("=" * 55)

    print("[MAP] Construiesc harta...")
    grid, x_min, y_min, res, _ = build_grid()

    print("[THETA*] Planific traseu...")
    path = theta_star(grid, x_min, y_min, res, START, TARGET)

    if path is None:
        print("[EROARE] Nu s-a gasit traseu!")
        exit(1)

    print(f"[THETA*] Traseu cu {len(path)} waypoints gasit.")

    connect()
    try:
        takeoff()
        success = fly_waypoints(get_cf(), path)
        if success:
            print("\n SUCCES — Zborul pe waypoints Theta* functioneaza!")
        else:
            print("\n ESEC — Verifica log-urile.")
        land()
    finally:
        disconnect()
