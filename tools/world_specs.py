"""Single source of truth for the three simulation worlds.

Used by generate_worlds.py (writes the Gazebo .world files) and by headless_check.py
(tests the navigation logic without Gazebo).
"""
T = 0.2          # wall thickness [m]
H_WALL = 1.0     # wall height [m]
H_OBS = 0.6      # obstacle height [m]


def hwall(y, x1, x2, out):
    """Horizontal wall whose INNER face is at y; out = +1 / -1 is the outward side."""
    return ((x1 + x2) / 2.0, y + out * T / 2.0, abs(x2 - x1), T)


def vwall(x, y1, y2, out):
    """Vertical wall whose INNER face is at x."""
    return (x + out * T / 2.0, (y1 + y2) / 2.0, T, abs(y2 - y1))


WORLDS = {}

# ---------------------------------------------------------------- A: waypoints
WORLDS['arena'] = dict(
    description='Open arena with obstacles for multi-waypoint navigation (A->B->C->Home)',
    spawn=(0.0, 0.0, 0.0),
    walls=[hwall(6.0, -2.2, 12.2, +1), hwall(-4.0, -2.2, 12.2, -1),
           vwall(-2.0, -4.2, 6.2, -1), vwall(12.0, -4.2, 6.2, +1)],
    obstacles=[('box', 2.0, 0.0, 0.6, 0.6),
               ('cyl', 6.0, 1.6, 0.3),
               ('box', 8.0, 0.3, 0.9, 0.5),
               ('box', 5.0, -2.6, 0.2, 2.8),      # partition wall (forces a detour)
               ('box', 3.0, -0.9, 0.6, 0.6)],
    markers=[('A', 4.0, 0.0, (0.1, 0.8, 0.1)), ('B', 8.0, 3.0, (0.1, 0.3, 0.9)),
             ('C', 8.0, -2.5, (0.95, 0.5, 0.1)), ('Home', 0.0, 0.0, (0.95, 0.9, 0.1))],
    camera=(5.0, 1.0, 17.0, 0.0, 1.5708, 0.0),
)

# ----------------------------------------------------------- B: branching corridor
WORLDS['branching'] = dict(
    description='Main corridor (2.0 m) with two 1.6 m dead-end branches',
    spawn=(0.0, 0.0, 0.0),
    walls=[hwall(1.0, -1.2, 3.2, +1), hwall(1.0, 4.8, 12.7, +1),
           hwall(-1.0, -1.2, 7.2, -1), hwall(-1.0, 8.8, 12.7, -1),
           vwall(-1.0, -1.2, 1.2, -1), vwall(12.5, -1.2, 1.2, +1),
           # branch 1 (north, at x = 4)
           vwall(3.2, 1.0, 4.2, -1), vwall(4.8, 1.0, 4.2, +1), hwall(4.0, 3.0, 5.0, +1),
           # branch 2 (south, at x = 8)
           vwall(7.2, -4.2, -1.0, -1), vwall(8.8, -4.2, -1.0, +1), hwall(-4.0, 7.0, 9.0, -1)],
    obstacles=[('box', 6.0, -0.55, 0.4, 0.5),
               ('box', 3.325, 2.1, 0.25, 0.25)],
    markers=[('J1', 4.0, 0.0, (0.1, 0.8, 0.1)), ('Branch1', 4.0, 2.8, (0.1, 0.3, 0.9)),
             ('J2', 8.0, 0.0, (0.1, 0.8, 0.1)), ('Branch2', 8.0, -2.8, (0.1, 0.3, 0.9)),
             ('MainEnd', 11.5, 0.0, (0.95, 0.5, 0.1)), ('Home', 0.0, 0.0, (0.95, 0.9, 0.1))],
    camera=(6.0, 0.0, 19.0, 0.0, 1.5708, 0.0),
)

# ------------------------------------------------------------- C: coverage corridor
WORLDS['coverage'] = dict(
    description='Wide empty corridor 12.0 m x 3.2 m for lawn-mower style coverage',
    spawn=(0.0, -1.06, 0.0),
    walls=[hwall(1.6, -0.8, 11.6, +1), hwall(-1.6, -0.8, 11.6, -1),
           vwall(-0.6, -1.8, 1.8, -1), vwall(11.4, -1.8, 1.8, +1)],
    obstacles=[],
    markers=[('A', -0.2, 0.0, (0.1, 0.8, 0.1)), ('B', 11.0, 0.0, (0.9, 0.15, 0.15))],
    camera=(5.4, 0.0, 17.0, 0.0, 1.5708, 0.0),
)
