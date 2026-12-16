from math import pi

# x, y (metres), yaw (radians), counterclockwise in the map frame
GOALS = [
    (1.62, 1.03, 2.5),
    (0.80, 1.23, pi),
    (-1.32, 1.23, -2.5),
    (-1.73, 0.66, -pi / 2),
    (-1.73, -0.84, -0.8),
    (-1.15, -1.23, 0.0),
    (0.82, -1.23, 0.7),
    (1.32, -0.46, 1.1),
    (1.54, 0.02, pi / 2),
]
RADIUS = 0.30
TIME_LIMIT = 140.0
