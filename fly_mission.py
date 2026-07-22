"""
fly_mission.py — Orchestrator principal misiune S&R
"""
import math
import os
from modules.hlc_flight import connect, disconnect, takeoff, land, get_cf, get_pos, Z_FLIGHT, hover_hold
from modules.map_builder import build_grid, world_to_grid, is_blocked
from modules.theta_star import theta_star
from modules.mission_flight import fly_waypoints
from modules.drop_kit import drop_kit
from modules.exploration import explore_and_detect

START = (-15.0, 0.0)
APPROACH_RADIUS = 8.0  # m — drona se opreste la 8m de victima

ALL_VICTIMS = [
    (-35.0,  11.0, 'V2'),
    (-26.69, -36.99, 'V3'),
    ( 14.0,  28.0, 'V4'),
    ( 21.0, -24.0, 'V5'),
    ( 43.0,  13.0, 'V6'),
    ( 71.0,  21.0, 'V7'),
]

def _select_victims_greedy(all_victims, n=3):
    selected = []
    remaining = list(all_victims)
    current = START
    for _ in range(n):
        nearest = min(remaining, key=lambda v: math.hypot(v[0]-current[0], v[1]-current[1]))
        selected.append(nearest)
        remaining.remove(nearest)
        current = (nearest[0], nearest[1])
    return selected

def _calc_approach(vx, vy, from_x, from_y, radius, grid, x_min, y_min, res):
    """Calculeaza approach point la 'radius' metri de victima."""
    dx = vx - from_x
    dy = vy - from_y
    dist = math.hypot(dx, dy)
    if dist <= radius:
        ax, ay = from_x, from_y
    else:
        ratio = (dist - radius) / dist
        ax = from_x + dx * ratio
        ay = from_y + dy * ratio
    ax = round(ax / res) * res
    ay = round(ay / res) * res

    # Cauta cel mai apropiat punct liber in raza de 10m
    row, col = world_to_grid(ax, ay, x_min, y_min, res)
    if is_blocked(grid, row, col):
        best = None
        best_dist = 999
        for dr in range(-20, 21):
            for dc in range(-20, 21):
                nr, nc = row + dr, col + dc
                if not is_blocked(grid, nr, nc):
                    d = math.hypot(dr, dc)
                    if d < best_dist:
                        best_dist = d
                        best = (x_min + nc * res, y_min + nr * res)
        if best:
            ax, ay = best
    return ax, ay

if __name__ == '__main__':
    selected = _select_victims_greedy(ALL_VICTIMS, 3)

    print("=" * 55)
    print("MISIUNE S&R — Start")
    for v in selected:
        print(f"    {v[2]}: zona estimativa ({v[0]}, {v[1]})")
    print("=" * 55)

    # Construieste harta
    print("\n[MAP] Construiesc harta...")
    grid, x_min, y_min, res, _ = build_grid()

    # Planifica TOATE traseele inainte de decolare
    print("\n[THETA*] Planific traseele...")
    routes = []
    current_pos = START

    for victim in selected:
        vx, vy, vname = victim
        cx, cy = current_pos
        cx_r = round(cx / res) * res
        cy_r = round(cy / res) * res
        ax, ay = _calc_approach(vx, vy, cx, cy, APPROACH_RADIUS, grid, x_min, y_min, res)
        path = theta_star(grid, x_min, y_min, res, (cx_r, cy_r), (ax, ay))
        if path is None:
            print(f"[EROARE] Nu s-a gasit traseu catre {vname}!")
            exit(1)
        routes.append((path, victim, (ax, ay)))
        print(f"[THETA*] {vname}: {len(path)} waypoints → approach ({ax:.1f}, {ay:.1f})")
        current_pos = (vx, vy)  # pozitia estimativa pentru urmatoarea planificare

    # Traseu intoarcere de la ultima victima la spawn
    lx, ly = round(current_pos[0]/res)*res, round(current_pos[1]/res)*res
    home_path = theta_star(grid, x_min, y_min, res, (lx, ly), START)
    if home_path is None:
        print("[EROARE] Nu s-a gasit traseu de intoarcere!")
        exit(1)
    print(f"[THETA*] home: {len(home_path)} waypoints")
    print("[THETA*] Toate traseele planificate!\n")

    # Acum conectare si decolare
    connect()
    try:
        takeoff()

        for path, victim, approach in routes:
            vx, vy, vname = victim
            ax, ay = approach
            print(f"\n[MISIUNE] ── {vname} ──")
            print(f"[MISIUNE] Zbor spre approach point ({ax:.1f}, {ay:.1f})...")

            # Zbor pe Theta* la approach point
            fly_waypoints(get_cf(), path, final_hover=True)

            # Stabilizare dupa fly_waypoints, inainte de explore_and_detect
            hover_hold(get_cf(), 1.0)

            # Reset flag YOLO — ignora detectiile din timpul zborului
            if os.path.exists("VICTIMA_GASITA.txt"):
                os.remove("VICTIMA_GASITA.txt")
            if os.path.exists("VICTIMA_GASITA.txt"):
                os.remove("VICTIMA_GASITA.txt")

            # Explorare spirala cu YOLO
            print(f"[MISIUNE] Explorare zona {vname}...")
            detected, drop_x, drop_y = explore_and_detect(get_cf(), (vx, vy), grid, x_min, y_min, res)

            # Stabilizare dupa explore_and_detect, inainte de drop_kit
            hover_hold(get_cf(), 1.0)

            if detected:
                print(f"[MISIUNE] Victima detectata! Drop medkit la ({drop_x:.1f}, {drop_y:.1f})")
                drop_kit(get_cf(), (drop_x, drop_y))
                hover_hold(get_cf(), 1.0)
            else:
                print(f"[MISIUNE] {vname} nedetectata.")

        # Intoarcere la spawn
        print("\n[MISIUNE] Intoarcere la spawn...")
        cx, cy, _ = get_pos()
        cx_r, cy_r = round(cx/res)*res, round(cy/res)*res
        final_home = theta_star(grid, x_min, y_min, res, (cx_r, cy_r), START)
        if final_home:
            success = fly_waypoints(get_cf(), final_home, final_hover=True)
            if not success:
                print("[MISIUNE] Timeout la intoarcere — replanific Theta* si reincerc.")
                cx, cy, _ = get_pos()
                cx_r, cy_r = round(cx/res)*res, round(cy/res)*res
                retry_home = theta_star(grid, x_min, y_min, res, (cx_r, cy_r), START)
                if retry_home:
                    fly_waypoints(get_cf(), retry_home, final_hover=True)

        hover_hold(get_cf(), 3.0)
        land()
        print("\n✓ MISIUNE COMPLETA!")

    except Exception as e:
        import traceback
        print(f"\n[EROARE] {e}")
        traceback.print_exc()
        land()
    finally:
        disconnect()
