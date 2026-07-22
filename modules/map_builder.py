"""
modules/map_builder.py — Extragere hartă 2D din small_city.sdf
Construiește un grid de obstacole pentru navigație (Theta*)
și vizualizează harta cu matplotlib.
"""
import re
import math
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches

# ── Configurare grid ─────────────────────────────────────────────────────────
RESOLUTION  = 0.5        # m/celulă — rezoluție grid
WORLD_X_MIN = -65.0      # m — limitele lumii
WORLD_X_MAX =  115.0
WORLD_Y_MIN = -60.0
WORLD_Y_MAX =  65.0

SDF_PATH = '/home/robert/CrazySim/crazyflie-firmware/tools/crazyflie-simulation/simulator_files/gazebo/worlds/small_city.sdf'

# ── Bounding boxes exacte din mesh-uri ───────────────────────────────────────
# Format: (x_min, x_max, y_min, y_max, safety_margin)
SAFETY_BLDG = 2.5
SAFETY_VEH  = 1.0

MODEL_BBOX_EXACT = {
    'house_1':           ( -8.70,  7.85,  -6.87,  6.11, SAFETY_BLDG),
    'house_2':           ( -4.60,  8.40,  -4.41,  5.59, SAFETY_BLDG),
    'house_3':           ( -8.62,  4.38,  -1.74,  2.26, SAFETY_BLDG),
    'apartment':         (-10.57, 10.43, -11.57, 11.43, SAFETY_BLDG),
    'fast_food':         (-13.25, 11.75,  -8.07,  7.93, SAFETY_BLDG),
    'post_office':       ( -4.69,  5.31,  -2.88,  5.12, SAFETY_BLDG),
    'law_office':        ( -2.89,  4.11,  -3.41,  2.59, SAFETY_BLDG),
    'salon':             ( -3.65,  4.35,  -3.35,  2.65, SAFETY_BLDG),
    'thrift_shop':       ( -4.35,  3.65,  -3.36,  2.64, SAFETY_BLDG),
    'osrf_first_office': (-14.15, 11.85, -12.00,  7.00, SAFETY_BLDG),
    'radio_tower':       ( -6.00,  6.00,  -7.50,  6.50, SAFETY_BLDG),
    'gas_station':       (-10.12,  9.88, -23.82,  6.18, SAFETY_BLDG),
    'pickup':            ( -2.98,  3.02,  -1.28,  1.72, SAFETY_VEH),
    'hatchback':         ( -2.39,  1.61,  -0.55,  1.45, SAFETY_VEH),
    'hatchback_red':     ( -2.39,  1.61,  -0.55,  1.45, SAFETY_VEH),
    'hatchback_blue':    ( -2.39,  1.61,  -0.55,  1.45, SAFETY_VEH),
    'ambulance':         ( -3.99,  4.01,  -3.06,  3.94, SAFETY_VEH),
    'suv':               ( -2.44,  2.56,  -1.45,  0.55, SAFETY_VEH),
    'truss_bridge':      (0, 0, 0, 0, 0),
    'person_standing':   (0, 0, 0, 0, 0),
}

# Nu mai avem nevoie de MODEL_SCALE separat - scale e deja aplicat in bbox
MODEL_SCALE = {}

# Pozitii reale extrase din Gazebo runtime via gz topic /world/small_city/pose/info
# Format: (name, x, y, yaw_rad, model_type)
WORLD_OBJECTS = [
    # Cladiri
    ('house_1_66',          61.74,  22.76, -1.5708, 'house_1'),
    ('house_1_67',          86.62,  27.93,  3.1416, 'house_1'),
    ('house_3_68',          96.43,  14.14,  0.0,    'house_3'),
    ('house_2_71',          76.71,  13.40,  0.0,    'house_2'),
    ('gas_station_73',      61.88, -30.82,  3.1416, 'gas_station'),
    ('apartment_76',        87.36, -21.48, -1.5708, 'apartment'),
    ('law_office_82',        8.47,   9.36,  0.0,    'law_office'),
    ('thrift_shop_83',       1.35,   9.36,  0.0,    'thrift_shop'),
    ('apartment_86',         1.57,  27.57,  0.0,    'apartment'),
    ('osrf_first_office_87',27.00,  20.15,  1.5708, 'osrf_first_office'),
    ('fast_food_93',        28.25, -13.93,  0.0,    'fast_food'),
    ('radio_tower_124',     14.00, -22.50,  0.0,    'radio_tower'),
    ('house_2_125',          1.61, -14.15,  3.1416, 'house_2'),
    ('house_2_126',         -0.59, -26.60, -1.5708, 'house_2'),
    ('post_office_143',    -26.69,  11.12,  3.1416, 'post_office'),
    ('house_1_146',        -27.49,  25.34, -1.5708, 'house_1'),
    ('salon_154',          -27.65,  -9.35,  3.1416, 'salon'),
    ('law_office_155',     -34.89,  -9.41,  3.1416, 'law_office'),
    ('house_3_156',        -33.39, -21.30, -1.5708, 'house_3'),
    ('house_3_157',        -28.13, -32.93,  0.0,    'house_3'),
    ('house_3_158',        -25.74, -19.38,  1.5708, 'house_3'),
    # Vehicule
    ('ambulance_72',        63.99,   7.06,  0.0,    'ambulance'),
    ('hatchback_red_75',    61.90, -12.36,  0.0,    'hatchback_red'),
    ('pickup_147',         -36.72,  21.02, -1.5708, 'pickup'),
    ('pickup_242',         -12.45, -20.90,  1.5708, 'pickup'),
    ('suv_243',             42.45, -34.74, -1.5708, 'suv'),
    ('pickup_244',          47.55, -27.54, -1.5708, 'pickup'),
    ('hatchback_blue_245', -17.55,  32.93,  1.5708, 'hatchback_blue'),
    ('pickup_246',         -12.45,  30.69,  1.5708, 'pickup'),
    ('hatchback_247',       42.45,  28.06, -1.5708, 'hatchback'),
    ('pickup_248',          47.55,  13.81, -1.5708, 'pickup'),
    ('pickup_249',         -25.00,  -2.55,  0.0,    'pickup'),
    ('hatchback_250',      -21.61,   2.55,  0.0,    'hatchback'),
    ('suv_251',             21.44,  -2.55,  0.0,    'suv'),
    ('hatchback_blue_252',   7.09,   2.55,  0.0,    'hatchback_blue'),
    ('pickup_253',          81.53,  -2.55,  0.0,    'pickup'),
    ('suv_254',             91.14,   2.55,  0.0,    'suv'),
]

# ── Construire grid ───────────────────────────────────────────────────────────

def build_grid():
    """
    Construiește grid-ul de obstacole folosind pozitiile reale din Gazebo.
    Returnează: (grid, x_min, y_min, resolution, obstacle_list)
    """
    cols = int((WORLD_X_MAX - WORLD_X_MIN) / RESOLUTION)
    rows = int((WORLD_Y_MAX - WORLD_Y_MIN) / RESOLUTION)
    grid = np.zeros((rows, cols), dtype=np.uint8)
    obstacle_list = []

    for (name, ox, oy, yaw, model) in WORLD_OBJECTS:
        if model not in MODEL_BBOX_EXACT:
            print(f"[MAP] Model necunoscut: {model} — ignorat")
            continue

        xmin, xmax, ymin, ymax, safety = MODEL_BBOX_EXACT[model]

        if xmin == 0 and xmax == 0:
            continue  # ignorat

        # Aplica scala daca exista
        scale = MODEL_SCALE.get(model, 1.0)
        xmin *= scale; xmax *= scale
        ymin *= scale; ymax *= scale

        # Aplica safety margin
        xmin -= safety; xmax += safety
        ymin -= safety; ymax += safety

        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        # FIX: iteram prin celulele din grid din zona AABB a bbox-ului rotit
        # si verificam daca fiecare celula e in interiorul bbox-ului local

        # Calculeaza AABB (axis-aligned bounding box) al bbox-ului rotit in world frame
        corners_local = [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]
        corners_world = []
        for lx, ly in corners_local:
            wx = ox + lx * cos_y - ly * sin_y
            wy = oy + lx * sin_y + ly * cos_y
            corners_world.append((wx, wy))

        aabb_xmin = min(w[0] for w in corners_world) - RESOLUTION
        aabb_xmax = max(w[0] for w in corners_world) + RESOLUTION
        aabb_ymin = min(w[1] for w in corners_world) - RESOLUTION
        aabb_ymax = max(w[1] for w in corners_world) + RESOLUTION

        # Iteram prin toate celulele din AABB
        col_start = max(0, int((aabb_xmin - WORLD_X_MIN) / RESOLUTION))
        col_end   = min(cols, int((aabb_xmax - WORLD_X_MIN) / RESOLUTION) + 1)
        row_start = max(0, int((aabb_ymin - WORLD_Y_MIN) / RESOLUTION))
        row_end   = min(rows, int((aabb_ymax - WORLD_Y_MIN) / RESOLUTION) + 1)

        for row in range(row_start, row_end):
            for col in range(col_start, col_end):
                # Centrul celulei in world frame
                wx = WORLD_X_MIN + col * RESOLUTION + RESOLUTION / 2
                wy = WORLD_Y_MIN + row * RESOLUTION + RESOLUTION / 2

                # Transforma in coordonate locale ale bbox-ului (rotatie inversa)
                dx = wx - ox
                dy = wy - oy
                lx = dx * cos_y + dy * sin_y
                ly = -dx * sin_y + dy * cos_y

                # Verifica daca e in interiorul bbox-ului local
                if xmin <= lx <= xmax and ymin <= ly <= ymax:
                    grid[row][col] = 1

        obstacle_list.append({
            'name': name, 'model': model,
            'x': ox, 'y': oy, 'yaw': yaw,
            'xmin': xmin, 'xmax': xmax,
            'ymin': ymin, 'ymax': ymax,
            'safety': safety
        })

    # Zona libera fortata in jurul spawn-ului dronei
    SPAWN_X, SPAWN_Y = -15.0, 0.0
    SPAWN_CLEAR = 3.0
    for i in range(rows):
        for j in range(cols):
            wx = WORLD_X_MIN + j * RESOLUTION
            wy = WORLD_Y_MIN + i * RESOLUTION
            if math.hypot(wx - SPAWN_X, wy - SPAWN_Y) < SPAWN_CLEAR:
                grid[i][j] = 0

    print(f"[MAP] Grid: {cols}x{rows} @ {RESOLUTION}m/celulă")
    print(f"[MAP] Obstacole: {len(obstacle_list)}")
    blocked = np.sum(grid)
    print(f"[MAP] Celule blocate: {blocked}/{rows*cols} ({100*blocked/(rows*cols):.1f}%)")
    return grid, WORLD_X_MIN, WORLD_Y_MIN, RESOLUTION, obstacle_list

# ── Vizualizare ───────────────────────────────────────────────────────────────

def visualize(grid, x_min, y_min, resolution, obstacle_list=None,
              drone_path=None, victims=None, title="Hartă 2D — Small City"):
    """
    Vizualizează harta 2D cu obstacole, traseul dronei și victime.
    """
    fig, ax = plt.subplots(1, 1, figsize=(14, 10))

    # Grid obstacole
    rows, cols = grid.shape
    x_max = x_min + cols * resolution
    y_max = y_min + rows * resolution

    ax.imshow(
        grid,
        origin='lower',
        extent=[x_min, x_max, y_min, y_max],
        cmap='Greys',
        alpha=0.7,
        vmin=0, vmax=1
    )

    # Contururi obstacole (bbox-urile originale in rosu, safety in portocaliu)
    if obstacle_list:
        for obs in obstacle_list:
            cx, cy = obs['x'], obs['y']
            yaw = obs['yaw']
            xmin = obs['xmin']
            xmax = obs['xmax']
            ymin = obs['ymin']
            ymax = obs['ymax']

            # Safety bbox — portocaliu transparent
            rect_s = patches.Rectangle(
                (xmin, ymin), xmax - xmin, ymax - ymin,
                linewidth=0.5, edgecolor='orange',
                facecolor='orange', alpha=0.15,
                transform=plt.matplotlib.transforms.Affine2D()
                    .rotate(yaw).translate(cx, cy) + ax.transData
            )
            ax.add_patch(rect_s)

            # Bbox real (fara safety) — rosu
            s = obs['safety']
            rect = patches.Rectangle(
                (xmin + s, ymin + s), (xmax-s) - (xmin+s), (ymax-s) - (ymin+s),
                linewidth=1, edgecolor='red', facecolor='none',
                transform=plt.matplotlib.transforms.Affine2D()
                    .rotate(yaw).translate(cx, cy) + ax.transData
            )
            ax.add_patch(rect)

    # Traseul dronei
    if drone_path and len(drone_path) > 1:
        path_x = [p[0] for p in drone_path]
        path_y = [p[1] for p in drone_path]
        ax.plot(path_x, path_y, 'b-', linewidth=2, label='Traseu dronă', zorder=5)
        ax.plot(path_x[0], path_y[0], 'go', markersize=10, label='Start', zorder=6)
        ax.plot(path_x[-1], path_y[-1], 'rs', markersize=10, label='Final', zorder=6)

    # Victime
    if victims:
        for i, (vx, vy, vname) in enumerate(victims):
            ax.plot(vx, vy, 'r*', markersize=15, zorder=7)
            # Cerc care arata zona de drop (2m raza)
            circle = plt.Circle((vx, vy), 2.0, color='red',
                               fill=False, linestyle='--', linewidth=1, alpha=0.5)
            ax.add_patch(circle)
            ax.annotate(vname, (vx, vy), textcoords="offset points",
                       xytext=(5, 5), fontsize=9, color='darkred', fontweight='bold')

    # Spawn dronei
    ax.plot(-15, 0, 'g^', markersize=12, label='Spawn dronă', zorder=6)
    ax.annotate('SPAWN', (-15, 0), textcoords="offset points",
               xytext=(5, 5), fontsize=8, color='green')

    # Formatare
    ax.set_xlim(x_min, x_max)
    ax.set_ylim(y_min, y_max)
    ax.set_xlabel('X (metri)')
    ax.set_ylabel('Y (metri)')
    ax.set_title(title)
    ax.grid(True, alpha=0.3, linewidth=0.5)
    ax.set_aspect('equal')
    ax.legend(loc='upper right')

    # Axa de coordonate
    ax.axhline(y=0, color='gray', linewidth=0.5, alpha=0.5)
    ax.axvline(x=0, color='gray', linewidth=0.5, alpha=0.5)

    plt.tight_layout()
    plt.savefig('/home/robert/CrazySim/harta_2d.png', dpi=150, bbox_inches='tight')
    print("[MAP] Hartă salvată: /home/robert/CrazySim/harta_2d.png")
    plt.show()

# ── Functii utilitare pentru Theta* ─────────────────────────────────────────

def world_to_grid(wx, wy, x_min, y_min, resolution):
    """Convertește coordonate world în indici grid."""
    col = int((wx - x_min) / resolution)
    row = int((wy - y_min) / resolution)
    return row, col

def grid_to_world(row, col, x_min, y_min, resolution):
    """Convertește indici grid în coordonate world (centrul celulei)."""
    wx = x_min + col * resolution + resolution / 2
    wy = y_min + row * resolution + resolution / 2
    return wx, wy

def is_blocked(grid, row, col):
    """Verifică dacă o celulă e blocată."""
    rows, cols = grid.shape
    if row < 0 or row >= rows or col < 0 or col >= cols:
        return True  # în afara lumii = blocat
    return grid[row][col] == 1

# ── Test standalone ──────────────────────────────────────────────────────────

if __name__ == '__main__':
    # Victime din SDF
    victims = [
        (-37.0,  13.0, 'V2'),
        (-20.0, -15.0, 'V3'),
        ( 18.0,  30.0, 'V4'),
        ( 25.0, -25.0, 'V5'),
        ( 45.0,  15.0, 'V6'),
        ( 73.0,  23.0, 'V7'),
    ]

    print("[MAP] Construiesc harta...")
    grid, x_min, y_min, res, obs_list = build_grid()

    print("[MAP] Vizualizez...")
    visualize(grid, x_min, y_min, res, obs_list,
              victims=victims,
              title="Hartă 2D Small City — Zone interzise dronă")
