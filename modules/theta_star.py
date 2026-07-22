"""
modules/theta_star.py — Planificare traseu Theta* pe harta 2D
Theta* este o varianta any-angle a lui A* care genereaza trasee mai scurte
prin verificarea line-of-sight intre noduri.
"""
import math
import heapq
import numpy as np
from modules.map_builder import build_grid, world_to_grid, grid_to_world, is_blocked

# ── Constante ────────────────────────────────────────────────────────────────
RESOLUTION = 0.5  # trebuie sa corespunda cu map_builder.RESOLUTION

# ── Line-of-sight check ───────────────────────────────────────────────────────

def _line_of_sight(grid, r0, c0, r1, c1):
    """
    Verifica daca exista vizibilitate directa intre doua celule grid.
    Foloseste algoritmul Bresenham pentru rasterizare linie.
    """
    dr = abs(r1 - r0)
    dc = abs(c1 - c0)
    r, c = r0, c0
    sr = 1 if r1 > r0 else -1
    sc = 1 if c1 > c0 else -1

    if dc > dr:
        err = dc / 2
        while c != c1:
            if is_blocked(grid, r, c):
                return False
            err -= dr
            if err < 0:
                r += sr
                err += dc
            c += sc
    else:
        err = dr / 2
        while r != r1:
            if is_blocked(grid, r, c):
                return False
            err -= dc
            if err < 0:
                c += sc
                err += dr
            r += sr

    return not is_blocked(grid, r1, c1)

# ── Theta* ───────────────────────────────────────────────────────────────────

def theta_star(grid, x_min, y_min, resolution, start_world, goal_world):
    """
    Planifica traseul optim any-angle de la start la goal evitand obstacolele.

    Args:
        grid: numpy array 2D cu obstacolele (1=blocat, 0=liber)
        x_min, y_min: originea gridului in world frame
        resolution: m/celula
        start_world: (x, y) punct de start in world frame
        goal_world:  (x, y) punct destinatie in world frame

    Returns:
        Lista de puncte (x, y) in world frame reprezentand traseul
        sau None daca nu exista traseu
    """
    # Converteste world -> grid
    sr, sc = world_to_grid(start_world[0], start_world[1], x_min, y_min, resolution)
    gr, gc = world_to_grid(goal_world[0],  goal_world[1],  x_min, y_min, resolution)

    rows, cols = grid.shape

    # Verifica daca start/goal sunt valide
    if is_blocked(grid, sr, sc):
        for dr in range(-3, 4):
            for dc in range(-3, 4):
                if not is_blocked(grid, sr+dr, sc+dc):
                    sr, sc = sr+dr, sc+dc
                    break

    if is_blocked(grid, gr, gc):
        for dr in range(-3, 4):
            for dc in range(-3, 4):
                if not is_blocked(grid, gr+dr, gc+dc):
                    gr, gc = gr+dr, gc+dc
                    break

    # Directii: 8-conectivitate
    directions = [
        (-1,0),(1,0),(0,-1),(0,1),
        (-1,-1),(-1,1),(1,-1),(1,1)
    ]

    g_score = {}
    parent  = {}
    closed  = set()

    start = (sr, sc)
    goal  = (gr, gc)

    g_score[start] = 0.0
    parent[start]  = start

    def heuristic(r, c):
        return math.hypot(gr - r, gc - c)

    open_heap = [(heuristic(sr, sc), sr, sc)]

    while open_heap:
        _, r, c = heapq.heappop(open_heap)
        node = (r, c)

        if node in closed:
            continue
        closed.add(node)

        if node == goal:
            path = []
            current = goal
            while current != parent[current]:
                wx, wy = grid_to_world(current[0], current[1], x_min, y_min, resolution)
                path.append((wx, wy))
                current = parent[current]
            wx, wy = grid_to_world(start[0], start[1], x_min, y_min, resolution)
            path.append((wx, wy))
            path.reverse()
            path[0]  = start_world
            path[-1] = goal_world
            return path

        for dr, dc in directions:
            nr, nc = r + dr, c + dc
            neighbor = (nr, nc)

            if not (0 <= nr < rows and 0 <= nc < cols):
                continue
            if is_blocked(grid, nr, nc):
                continue
            if neighbor in closed:
                continue

            # Theta*: incearca line-of-sight cu parintele nodului curent
            pr, pc = parent[node]

            if _line_of_sight(grid, pr, pc, nr, nc):
                # Path 2: direct de la parinte la vecin
                new_g = g_score[node] + math.hypot(nr - pr, nc - pc)
                if neighbor not in g_score or new_g < g_score[neighbor]:
                    g_score[neighbor] = new_g
                    parent[neighbor]  = (pr, pc)
                    f = new_g + heuristic(nr, nc)
                    heapq.heappush(open_heap, (f, nr, nc))
            else:
                # Path 1: prin nodul curent (A* clasic)
                move_cost = math.hypot(dr, dc)
                new_g = g_score[node] + move_cost
                if neighbor not in g_score or new_g < g_score[neighbor]:
                    g_score[neighbor] = new_g
                    parent[neighbor]  = node
                    f = new_g + heuristic(nr, nc)
                    heapq.heappush(open_heap, (f, nr, nc))

    print(f"[THETA*] Nu s-a gasit traseu de la {start_world} la {goal_world}")
    return None

# ── Planificare traseu complet misiune ───────────────────────────────────────

def plan_mission(start, victims, grid, x_min, y_min, resolution):
    """
    Planifica traseul complet: start -> v1 -> v2 -> v3 -> start

    Args:
        start:      (x, y) pozitia de start
        victims:    lista de (x, y) pozitii victime (max 3)
        grid, x_min, y_min, resolution: harta 2D

    Returns:
        dict cu traseele: {'to_v1': [...], 'to_v2': [...], 'to_v3': [...], 'home': [...]}
        sau None la eroare
    """
    routes = {}
    waypoints = [start] + list(victims) + [start]
    keys = ['to_v1', 'to_v2', 'to_v3', 'home']

    for i, key in enumerate(keys):
        src = waypoints[i]
        dst = waypoints[i + 1]
        print(f"[THETA*] Planific {key}: {src} → {dst}")
        path = theta_star(grid, x_min, y_min, resolution, src, dst)
        if path is None:
            print(f"[THETA*] EROARE: Nu s-a gasit traseu pentru {key}!")
            return None
        routes[key] = path
        print(f"[THETA*] {key}: {len(path)} waypoints, distanta {_path_length(path):.1f}m")

    return routes

def _path_length(path):
    total = 0
    for i in range(1, len(path)):
        total += math.hypot(path[i][0]-path[i-1][0], path[i][1]-path[i-1][1])
    return total

# ── Vizualizare traseu pe harta ───────────────────────────────────────────────

def visualize_plan(routes, victims, start):
    """Vizualizeaza traseul planificat pe harta 2D."""
    from modules.map_builder import build_grid, visualize

    grid, x_min, y_min, res, obs_list = build_grid()

    full_path = []
    for key in ['to_v1', 'to_v2', 'to_v3', 'home']:
        if key in routes:
            full_path.extend(routes[key])

    victims_display = [(v[0], v[1], f'V{i+1}') for i, v in enumerate(victims)]

    visualize(grid, x_min, y_min, res, obs_list,
              drone_path=full_path,
              victims=victims_display,
              title="Theta* — Traseu planificat misiune S&R")

# ── Test standalone ──────────────────────────────────────────────────────────

if __name__ == '__main__':
    import random

    ALL_VICTIMS = [
        (-37.0,  13.0),   # V2
        (-20.0, -11.0),   # V3
        ( 16.0,  30.0),   # V4
        ( 23.0, -25.5),   # V5
        ( 45.0,  15.0),   # V6
        ( 73.0,  23.0),   # V7
    ]

    START = (-15.0, 0.0)

    selected = random.sample(ALL_VICTIMS, 3)
    print(f"[MISIUNE] Victime selectate: {selected}")

    print("[MAP] Construiesc harta...")
    grid, x_min, y_min, res, obs_list = build_grid()

    print("[THETA*] Planific traseul...")
    routes = plan_mission(START, selected, grid, x_min, y_min, res)

    if routes:
        print("[THETA*] Traseu planificat cu succes!")
        visualize_plan(routes, selected, START)
    else:
        print("[THETA*] Planificare esecuata!")
