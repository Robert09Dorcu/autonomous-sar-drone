"""
modules/exploration.py — Explorare prin orbit sweep pentru detecție victime

Drona orbitează pe circumferința unui cerc în jurul zonei estimative,
cu fața (yaw) mereu orientată spre centrul zonei.
Camera acoperă permanent interiorul cercului → YOLO detectează victima.

După detecție: drona se apropie de victimă pas cu pas ghidată de
dimensiunea bounding box-ului YOLO până la distanța de drop.
"""
import math
import time
import os
from modules.hlc_flight import get_pos, get_yaw, Z_FLIGHT, SEND_RATE, ARRIVE_TOL, hover_hold
from modules.theta_star import theta_star
from modules.mission_flight import fly_waypoints

# ── Constante ─────────────────────────────────────────────────────────────────
FLAG_FILE      = "VICTIMA_GASITA.txt"
BBOX_FILE      = "YOLO_BBOX.txt"          # fișier cu dimensiunea bbox curentă
EXPLORE_Z      = 1.8    # m — altitudine explorare
EXPLORE_SPD    = 1.5    # m/s — viteză orbitare
ORBIT_RADIUS   = 8.0    # m — raza orbitei
N_ORBIT_PTS    = 12     # număr puncte pe circumferință (la 30° fiecare)
CHECK_INTERVAL = 0.1    # s — verificare YOLO frecventă
SEND_RATE_EXP  = 0.02   # s — 50Hz în explorare

# Apropierea de victimă după detecție
APPROACH_BBOX_TARGET = 200   # px — era 320, prea aproape
APPROACH_STEP        = 0.3   # m — era 0.5, pași mai mici

# Constante noi
ORBIT_RADII    = [10.0, 8.0, 6.0]  # m — pentru selectarea razei optime
N_ORBIT_ANGLES = 24                # unghiuri la 15° fiecare
BBOX_H_TRIGGER = 320               # px — același prag ca APPROACH_BBOX_TARGET

# ── Flag global explorare activă ──────────────────────────────────────────────
_exploration_active = False

def is_exploration_active():
    return _exploration_active

# ── YOLO flag helpers ─────────────────────────────────────────────────────────

def _check_yolo():
    """Verifică flagul YOLO — valid DOAR când explorarea e activă."""
    if not _exploration_active:
        return False
    return os.path.exists(FLAG_FILE)

def _get_bbox_h():
    """Citește înălțimea bbox-ului curent din fișierul YOLO_BBOX.txt."""
    try:
        if os.path.exists(BBOX_FILE):
            content = open(BBOX_FILE).read().strip()
            return int(content)
    except:
        pass
    return 0

def _consume_flag():
    if os.path.exists(FLAG_FILE):
        try:
            content = open(FLAG_FILE).read()
            os.remove(FLAG_FILE)
            return content
        except:
            pass
    return ""

def _reset_flag():
    try:
        if os.path.exists(FLAG_FILE):
            os.remove(FLAG_FILE)
        if os.path.exists(BBOX_FILE):
            os.remove(BBOX_FILE)
    except:
        pass

# ── Generare puncte orbită adaptive ──────────────────────────────────────────

def _generate_orbit_candidates(cx, cy, grid, x_min, y_min, resolution):
    """
    Generează puncte de orbită CIRCULARE uniforme.
    Alege o singură rază optimă (cea mai mică la care 80%+ puncte sunt libere).
    Returnează candidați sortați CIRCULAR pornind din direcția dronei.
    """
    from modules.map_builder import world_to_grid, is_blocked

    x, y, _ = get_pos()
    start_angle = math.degrees(math.atan2(y - cy, x - cx))

    # Selectează raza optimă
    best_radius = None
    for r in ORBIT_RADII:
        free_count = 0
        for i in range(N_ORBIT_ANGLES):
            angle = math.radians(start_angle + i * (360.0 / N_ORBIT_ANGLES))
            px = cx + r * math.cos(angle)
            py = cy + r * math.sin(angle)
            row, col = world_to_grid(px, py, x_min, y_min, resolution)
            if not is_blocked(grid, row, col):
                free_count += 1
        if free_count >= int(0.8 * N_ORBIT_ANGLES):
            best_radius = r
            break
    if best_radius is None:
        best_radius = ORBIT_RADII[-1]  # ultima rază chiar dacă e mai blocată

    # Generează candidați pe raza fixă, reținând indexul pentru a detecta gap-uri
    candidates_with_idx = []
    for i in range(N_ORBIT_ANGLES):
        angle_deg = start_angle + i * (360.0 / N_ORBIT_ANGLES)
        angle = math.radians(angle_deg)
        px = cx + best_radius * math.cos(angle)
        py = cy + best_radius * math.sin(angle)
        row, col = world_to_grid(px, py, x_min, y_min, resolution)
        if not is_blocked(grid, row, col):
            yaw_toward = math.degrees(math.atan2(cy - py, cx - px))
            candidates_with_idx.append((px, py, yaw_toward, i))

    if not candidates_with_idx:
        return []

    # Grupează candidații în arce continue (fără sărim peste obstacole)
    arcs = []
    current_arc = [candidates_with_idx[0]]
    for j in range(1, len(candidates_with_idx)):
        if candidates_with_idx[j][3] == candidates_with_idx[j-1][3] + 1:
            current_arc.append(candidates_with_idx[j])
        else:
            arcs.append(current_arc)
            current_arc = [candidates_with_idx[j]]
    arcs.append(current_arc)

    # Unește ultimul arc cu primul dacă fac un cerc complet (wrap-around)
    if len(arcs) > 1 and arcs[-1][-1][3] == N_ORBIT_ANGLES - 1 and arcs[0][0][3] == 0:
        arcs[0] = arcs[-1] + arcs[0]
        arcs.pop()

    # Selectează cel mai lung arc continuu
    best_arc = max(arcs, key=len)
    candidates = [(px, py, yaw) for px, py, yaw, _ in best_arc]

    print(f"[EXPLORE] Raza orbita: {best_radius}m, arc continuu: {len(candidates)}/{N_ORBIT_ANGLES} puncte")
    return candidates

# ── Zbor pe segment Theta* cu verificare YOLO ────────────────────────────────

def _fly_segment_with_yolo(cf, path, target_yaw, cx=None, cy=None):
    """
    Zboară pe un traseu Theta* (listă de waypoints) la EXPLORE_Z,
    cu yaw interpolat gradual spre target_yaw.
    Dacă cx, cy sunt furnizate, target_yaw e recalculat dinamic la fiecare
    waypoint ca direcția de la poziția curentă spre centrul victimei.
    Verifică YOLO la fiecare CHECK_INTERVAL secunde.
    Returns: True dacă YOLO a detectat victima, False dacă a ajuns normal.
    """
    cmd = cf.commander
    current_yaw = get_yaw()
    t_last_yolo = time.time()

    for wp_x, wp_y in path:
        if cx is not None and cy is not None:
            x, y, _ = get_pos()
            target_yaw = math.degrees(math.atan2(cy - y, cx - x))

        t_start = time.time()
        while True:
            x, y, _ = get_pos()
            dist = math.hypot(wp_x - x, wp_y - y)
            if dist < ARRIVE_TOL:
                break
            if time.time() - t_start > 20.0:
                break

            if time.time() - t_last_yolo > CHECK_INTERVAL:
                t_last_yolo = time.time()
                if _check_yolo():
                    print("[EXPLORE] YOLO: Victimă detectată!")
                    # Decelerare graduala (1.0s) spre pozitia curenta — fara stop brusc
                    x0, y0, _ = get_pos()
                    decel_steps = int(1.0 / SEND_RATE_EXP)
                    for di in range(decel_steps):
                        decel_factor = max(1.0 - di / decel_steps, 0.0)
                        x, y, _ = get_pos()
                        step = EXPLORE_SPD * decel_factor * SEND_RATE_EXP
                        dist_stop = math.hypot(x0 - x, y0 - y)
                        ratio = min(step / max(dist_stop, 0.01), 1.0)
                        ix = x + (x0 - x) * ratio
                        iy = y + (y0 - y) * ratio
                        cmd.send_position_setpoint(ix, iy, EXPLORE_Z, current_yaw)
                        time.sleep(SEND_RATE_EXP)
                    # Stabilizare finala pe pozitia atinsa
                    x, y, _ = get_pos()
                    for _ in range(int(0.5 / SEND_RATE_EXP)):
                        cmd.send_position_setpoint(x, y, EXPLORE_Z, current_yaw)
                        time.sleep(SEND_RATE_EXP)
                    return True

            diff = target_yaw - current_yaw
            while diff > 180: diff -= 360
            while diff < -180: diff += 360
            if abs(diff) > 2.0:
                current_yaw += math.copysign(2.0, diff)
            else:
                current_yaw = target_yaw

            step = EXPLORE_SPD * SEND_RATE_EXP
            ratio = min(step / max(dist, 0.01), 1.0) * 8
            ix = x + (wp_x - x) * ratio
            iy = y + (wp_y - y) * ratio
            cmd.send_position_setpoint(ix, iy, EXPLORE_Z, current_yaw)
            time.sleep(SEND_RATE_EXP)

    return False

# ── Apropiere de victimă după detecție ───────────────────────────────────────

def _approach_victim(cf, cx, cy):
    """
    Avansează fluid spre victimă verificând BBOX_H continuu.
    Zbor lin fără opriri între pași.
    """
    cmd = cf.commander
    print("[EXPLORE] Apropiere fluidă de victimă...")

    # Hover activ 1.5s pentru stabilizare inainte de a incepe miscarea
    hover_hold(cf, 1.5)

    # Pauză 1.0s după detecție înainte să pornim
    hover_hold(cf, 1.0)

    x, y, _ = get_pos()
    yaw_toward = math.degrees(math.atan2(cy - y, cx - x))

    # Hover 1s cu fața spre victimă pentru stabilizare
    for _ in range(int(1.0 / SEND_RATE_EXP)):
        cmd.send_position_setpoint(x, y, EXPLORE_Z, yaw_toward)
        time.sleep(SEND_RATE_EXP)

    t_last_bbox = time.time()
    bbox_h = 0

    for step in range(40):  # max 40 pași = 12m
        x, y, _ = get_pos()
        dx = cx - x
        dy = cy - y
        dist = math.hypot(dx, dy)

        # Citește BBOX_H la fiecare 0.2s
        if time.time() - t_last_bbox > 0.2:
            bbox_h = _get_bbox_h()
            t_last_bbox = time.time()
            print(f"[EXPLORE] Pas {step+1}: bbox_H={bbox_h}px (target={APPROACH_BBOX_TARGET}px), dist={dist:.1f}m")

        if bbox_h >= APPROACH_BBOX_TARGET:
            print(f"[EXPLORE] Distanță optimă atinsă. Drop la ({x:.1f}, {y:.1f})")
            return x, y

        if dist < 2.0:
            print(f"[EXPLORE] La 2m de victimă — stop.")
            return x, y

        yaw_toward = math.degrees(math.atan2(cy - y, cx - x))
        ratio = min(APPROACH_STEP / max(dist, 0.01), 1.0)
        tx = x + dx * ratio
        ty = y + dy * ratio

        # Zbor fluid spre target_point fără oprire
        t_seg = time.time()
        while True:
            x, y, _ = get_pos()
            dist_wp = math.hypot(tx - x, ty - y)
            if dist_wp < 0.15 or time.time() - t_seg > 3.0:
                break
            step_r = EXPLORE_SPD * SEND_RATE_EXP
            ratio_r = min(step_r / max(dist_wp, 0.01), 1.0) * 8
            ix = x + (tx - x) * ratio_r
            iy = y + (ty - y) * ratio_r
            cmd.send_position_setpoint(ix, iy, EXPLORE_Z, yaw_toward)
            time.sleep(SEND_RATE_EXP)

    x, y, _ = get_pos()
    print(f"[EXPLORE] Max pași atinși. Drop la ({x:.1f}, {y:.1f})")
    return x, y

# ── Funcție principală explorare ──────────────────────────────────────────────

def explore_and_detect(cf, victim_estimate, grid, x_min, y_min, resolution):
    global _exploration_active

    cx, cy = victim_estimate
    cmd = cf.commander

    print(f"[EXPLORE] Orbit sweep adaptiv: centru ({cx:.1f}, {cy:.1f})")

    _reset_flag()
    time.sleep(0.5)
    _reset_flag()
    print("[EXPLORE] Flag YOLO resetat.")

    try:
        # Hover de stabilizare la Z_FLIGHT
        x, y, _ = get_pos()
        yaw = get_yaw()
        for _ in range(int(1.0 / SEND_RATE_EXP)):
            cmd.send_position_setpoint(x, y, Z_FLIGHT, yaw)
            time.sleep(SEND_RATE_EXP)

        # Generează candidații adaptivi
        candidates = _generate_orbit_candidates(cx, cy, grid, x_min, y_min, resolution)
        print(f"[EXPLORE] {len(candidates)} puncte de orbită găsite din {N_ORBIT_ANGLES} unghiuri.")

        if not candidates:
            print("[EXPLORE] Niciun punct de orbită liber — abandon.")
            return False, 0, 0

        # Activez YOLO doar acum
        _exploration_active = True
        print("[EXPLORE] Explorare ACTIVĂ. Pornesc orbita...")

        # Eliminat sortarea pe distanta pentru a pastra ordinea circulara
        first_x, first_y, first_yaw = candidates[0]

        # Planifică traseu Theta* până la primul punct (ocolind casele)
        # exact cum e descris în teză
        cx_drone, cy_drone, _ = get_pos()
        cx_r = round(cx_drone / resolution) * resolution
        cy_r = round(cy_drone / resolution) * resolution
        fx_r = round(first_x / resolution) * resolution
        fy_r = round(first_y / resolution) * resolution
        
        print(f"[EXPLORE] Planificare Theta* spre start orbită: ({fx_r:.1f}, {fy_r:.1f})...")
        path_to_orbit = theta_star(grid, x_min, y_min, resolution, (cx_r, cy_r), (fx_r, fy_r))
        if path_to_orbit:
            fly_waypoints(cf, path_to_orbit, final_hover=True)
            print("[EXPLORE] Am ajuns la începutul orbitei!")
        else:
            print("[EXPLORE] Eroare Theta* spre orbită! Zbor direct ca fallback...")

        # Coboara la EXPLORE_Z pe loc, cu rotatie graduala spre first_yaw in acelasi loop
        x, y, z0 = get_pos()
        current_yaw = get_yaw()
        descent_steps = int(2.0 / SEND_RATE_EXP)
        for i in range(descent_steps):
            z_current = z0 + (EXPLORE_Z - z0) * (i / descent_steps)
            diff = first_yaw - current_yaw
            while diff > 180: diff -= 360
            while diff < -180: diff += 360
            if abs(diff) > 2.0:
                current_yaw += math.copysign(2.0, diff)
            else:
                current_yaw = first_yaw
            cmd.send_position_setpoint(x, y, z_current, current_yaw)
            time.sleep(SEND_RATE_EXP)

        # Rotatie graduala spre yaw-ul primului punct de orbita, inainte de start
        target_yaw0 = candidates[0][2]
        current_yaw = get_yaw()
        t_rot_start = time.time()
        while time.time() - t_rot_start < 3.0:
            diff = target_yaw0 - current_yaw
            while diff > 180: diff -= 360
            while diff < -180: diff += 360
            if abs(diff) < 1.5:
                break
            current_yaw += math.copysign(min(3.0, abs(diff)), diff)
            x, y, _ = get_pos()
            cmd.send_position_setpoint(x, y, EXPLORE_Z, current_yaw)
            time.sleep(SEND_RATE_EXP)
        print(f"[EXPLORE] Orientat spre primul punct de orbita (yaw={current_yaw:.0f}°).")

        # Orbitează prin candidați — zbor direct interpolat (puncte apropiate pe acelasi cerc)
        for i, (px, py, yaw_center) in enumerate(candidates):
            print(f"[EXPLORE] Punct {i+1}/{len(candidates)}: ({px:.1f}, {py:.1f}), yaw={yaw_center:.0f}°")

            detected = _fly_segment_with_yolo(cf, [(px, py)], yaw_center, cx=cx, cy=cy)

            if detected:
                _consume_flag()
                print(f"[EXPLORE] Victimă detectată la punctul {i+1}!")

                drop_x, drop_y = _approach_victim(cf, cx, cy)
                return True, drop_x, drop_y

        print("[EXPLORE] Orbită completă — victimă nedetectată.")
        x, y, z0 = get_pos()
        yaw = get_yaw()
        climb_steps = int(2.0 / SEND_RATE_EXP)
        for i in range(climb_steps):
            z_current = z0 + (Z_FLIGHT - z0) * (i / climb_steps)
            cmd.send_position_setpoint(x, y, z_current, yaw)
            time.sleep(SEND_RATE_EXP)
        return False, 0, 0

    finally:
        _exploration_active = False
        print("[EXPLORE] Explorare INACTIVĂ.")
