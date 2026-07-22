"""
modules/hlc_flight.py — Modul de zbor fluid pentru CrazySim
Toate mișcările sunt interpolate lin, fără comenzi bruste.
"""
import time
import math
import threading
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig

# ── Constante ───────────────────────────────────────────────────────────────
URI        = 'udp://127.0.0.1:19850'
Z_FLIGHT   = 2.5    # m — altitudine croaziera
CRUISE_SPD = 1.5    # m/s — viteza croaziera (controlata prin interpolare)
ARRIVE_TOL = 0.4    # m — toleranta sosire
SEND_RATE  = 0.01   # s — 100Hz
YAW_RATE   = 25.0   # grade/s — viteza rotire lenta si controlata

# ── State global ─────────────────────────────────────────────────────────────
_state = {'x': -15.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0, 'ok': False}
_lock  = threading.Lock()
_cf    = None
_scf   = None

def _log_cb(timestamp, data, logconf):
    with _lock:
        _state['x']   = data.get('kalman.stateX', _state['x'])
        _state['y']   = data.get('kalman.stateY', _state['y'])
        _state['z']   = data.get('kalman.stateZ', _state['z'])
        _state['yaw'] = data.get('stabilizer.yaw', _state['yaw'])
        _state['ok']  = True

def get_pos():
    with _lock:
        return _state['x'], _state['y'], _state['z']

def get_yaw():
    with _lock:
        return _state['yaw']

def get_cf():
    return _cf

# ── Conectare ────────────────────────────────────────────────────────────────

def connect(uri=URI):
    global _cf, _scf
    cflib.crtp.init_drivers()
    _scf = SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache'))
    _scf.open_link()
    _cf = _scf.cf

    log = LogConfig('Pos', period_in_ms=50)
    log.add_variable('kalman.stateX', 'float')
    log.add_variable('kalman.stateY', 'float')
    log.add_variable('kalman.stateZ', 'float')
    log.add_variable('stabilizer.yaw', 'float')
    _cf.log.add_config(log)
    log.data_received_cb.add_callback(_log_cb)
    log.start()

    _cf.param.set_value('kalman.resetEstimation', '1')
    time.sleep(0.1)
    _cf.param.set_value('kalman.resetEstimation', '0')
    time.sleep(2.0)
    print("[HLC] Conectat si Kalman reset.")

def disconnect():
    global _scf
    if _scf:
        _scf.close_link()
    print("[HLC] Deconectat.")

# ── Utilitare ────────────────────────────────────────────────────────────────

def hover_stable(seconds=2.0, z=None):
    """
    Hover stabil — citeste pozitia o singura data dupa un delay de sync,
    apoi mentine acel punct fix pe toata durata.
    FIX: delay initial pentru a lasa log-ul sa se sincronizeze inainte
    de a citi coordonatele tinta.
    """
    time.sleep(0.3)  # FIX: asteapta sync log inainte de a citi pozitia
    x, y, _ = get_pos()
    if z is None:
        z = Z_FLIGHT  # FIX: nu folosi Z curent care poate fi 0.1m dupa timeout
    yaw = get_yaw()
    print(f"[HOVER] Stabilizare {seconds:.1f}s la ({x:.1f}, {y:.1f}, {z:.1f})...")
    for _ in range(int(seconds / SEND_RATE)):
        _cf.commander.send_position_setpoint(x, y, z, yaw)
        time.sleep(SEND_RATE)

def hover_hold(cf, seconds):
    """Hover activ pe loc pentru 'seconds' secunde.
    Trimite comenzi la 50Hz — nu lasă watchdog-ul să expire."""
    x, y, z = get_pos()
    yaw = get_yaw()
    steps = int(seconds / 0.02)
    for _ in range(steps):
        cf.commander.send_position_setpoint(x, y, z, yaw)
        time.sleep(0.02)

def _calc_yaw_to(x1, y1, x2, y2):
    return math.degrees(math.atan2(y2 - y1, x2 - x1))

# ── Rotatie ──────────────────────────────────────────────────────────────────

def rotate_to(target_yaw):
    """
    Roteste lin spre target_yaw verificand yaw-ul real din log.
    Returneaza yaw-ul real final pentru a fi folosit in zborul urmator.
    """
    x, y, z = get_pos()
    current_yaw = get_yaw()

    diff = target_yaw - current_yaw
    while diff > 180:
        diff -= 360
    while diff < -180:
        diff += 360

    if abs(diff) < 2.0:
        time.sleep(0.2)  # sync log
        return get_yaw()

    print(f"[YAW] {current_yaw:.1f}° → {target_yaw:.1f}° (diff={diff:.1f}°)")
    direction = 1.0 if diff > 0 else -1.0
    t_start = time.time()
    yaw_cmd = current_yaw

    while True:
        real_yaw = get_yaw()
        real_diff = target_yaw - real_yaw
        while real_diff > 180:
            real_diff -= 360
        while real_diff < -180:
            real_diff += 360

        if abs(real_diff) < 1.5:
            break
        if time.time() - t_start > 10.0:
            print(f"[YAW] Timeout. Yaw real: {real_yaw:.1f}°")
            break

        step = YAW_RATE * SEND_RATE
        yaw_cmd += direction * step
        _cf.commander.send_position_setpoint(x, y, z, yaw_cmd)
        time.sleep(SEND_RATE)

    # FIX: trimite target_yaw exact timp de 1.5s pentru a fixa orientarea
    x, y, z = get_pos()
    for _ in range(int(1.5 / SEND_RATE)):
        _cf.commander.send_position_setpoint(x, y, z, target_yaw)
        time.sleep(SEND_RATE)
    time.sleep(0.3)
    final_yaw = get_yaw()
    print(f"[YAW] Orientat. Yaw real: {final_yaw:.1f}°")
    return final_yaw

# ── Decolare ─────────────────────────────────────────────────────────────────

def takeoff(z=Z_FLIGHT):
    """
    Decolare lina cu rampa de altitudine.
    FIX: crestere graduala Z pentru a evita picarea dupa decolare.
    """
    x, y, _ = get_pos()
    yaw = get_yaw()
    print(f"[TAKEOFF] Decolare lina la {z}m...")

    # FIX: rampa lenta de la 0 la z in 5 secunde
    steps = int(5.0 / SEND_RATE)
    for i in range(steps):
        z_current = z * (i / steps)  # crestere liniara
        _cf.commander.send_position_setpoint(x, y, z_current, yaw)
        time.sleep(SEND_RATE)

    # Hover la altitudinea finala pentru stabilizare
    print(f"[TAKEOFF] La {z}m, stabilizare...")
    hover_stable(3.0, z=z)
    print("[TAKEOFF] Stabil in aer.")

# ── Zbor ortogonal cu accelerare lina ────────────────────────────────────────

def _fly_segment(tx, ty, tz, label="", yaw=None):
    """
    Zboara lin cu accelerare si decelerare progresiva.
    FIX: accepta yaw explicit pentru a evita lag-ul din get_yaw().
    """
    if yaw is None:
        time.sleep(0.2)  # sync daca nu e dat explicit
        yaw = get_yaw()

    print(f"[SEG] {label} → ({tx:.1f}, {ty:.1f})")
    t_start = time.time()
    timeout = max(30.0, math.hypot(tx - get_pos()[0], ty - get_pos()[1]) / 0.3 + 10.0)

    ix, iy = get_pos()[0], get_pos()[1]

    while True:
        cx, cy, _ = get_pos()
        dist_final = math.hypot(tx - cx, ty - cy)
        dist_interp = math.hypot(tx - ix, ty - iy)

        if dist_final < ARRIVE_TOL:
            hover_stable(1.0, z=tz)
            time.sleep(0.3)  # FIX: sync pozitie dupa stabilizare
            print(f"[SEG] Sosit. Eroare: {dist_final:.2f}m")
            return True

        if time.time() - t_start > timeout:
            print(f"[SEG] Timeout. Eroare: {dist_final:.2f}m")
            return False

        # FIX: decelerare progresiva — viteza scade cand distanta < 2m
        decel_factor = min(1.0, dist_final / 2.0)
        speed = CRUISE_SPD * max(decel_factor, 0.15)  # minim 15% viteza

        # FIX: "Lesa" - setpoint-ul nu avanseaza daca drona a ramas mult in urma (lag simulare)
        dist_setpoint = math.hypot(ix - cx, iy - cy)
        if dist_setpoint < 0.6:
            if dist_interp > 0.05:
                step = speed * SEND_RATE
                ratio = min(step / dist_interp, 1.0)
                ix += (tx - ix) * ratio
                iy += (ty - iy) * ratio

        _cf.commander.send_position_setpoint(ix, iy, tz, yaw)
        time.sleep(SEND_RATE)

def fly_to_ortho(target, z=Z_FLIGHT):
    """
    Zboara la target in doua segmente ortogonale.
    FIX: foloseste yaw-ul real returnat de rotate_to, nu get_yaw() cu lag.
    """
    tx, ty = target
    time.sleep(0.3)  # sync log dupa operatia precedenta
    x, y, _ = get_pos()

    # Segment X
    if abs(tx - x) > 0.5:
        yaw_x = 0.0 if tx > x else 180.0
        time.sleep(0.3)  # FIX: sync inainte de rotatie
        real_yaw = rotate_to(yaw_x)
        time.sleep(0.3)  # FIX: sync dupa rotatie
        x, y, _ = get_pos()  # reciteste pozitia
        _fly_segment(tx, y, z, label=f"X→{tx:.1f}", yaw=real_yaw)

    # Segment Y
    time.sleep(0.3)  # FIX: sync dupa segmentul X
    cx, cy, _ = get_pos()
    if abs(ty - cy) > 0.5:
        yaw_y = 90.0 if ty > cy else -90.0
        time.sleep(0.3)  # FIX: sync inainte de rotatie
        real_yaw = rotate_to(yaw_y)
        time.sleep(0.3)  # FIX: sync dupa rotatie
        cx, cy, _ = get_pos()  # reciteste pozitia
        _fly_segment(cx, ty, z, label=f"Y→{ty:.1f}", yaw=real_yaw)

    print(f"[ORTHO] Destinatie atinsa: ({tx:.1f}, {ty:.1f})")

# ── Aterizare ────────────────────────────────────────────────────────────────

def land():
    """Aterizare lina cu rampa descendenta."""
    hover_hold(_cf, 2.0)   # stabilizare inainte de aterizare
    x, y, z = get_pos()
    yaw = get_yaw()
    print("[LAND] Aterizare lina...")

    # FIX: rampa lenta de coborare
    steps = int(4.0 / SEND_RATE)
    for i in range(steps):
        z_current = z * (1.0 - i / steps)
        _cf.commander.send_position_setpoint(x, y, max(z_current, 0.05), yaw)
        time.sleep(SEND_RATE)

    _cf.commander.send_stop_setpoint()
    print("[LAND] Aterizat.")
