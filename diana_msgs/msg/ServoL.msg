# Cartesian servo command. pose = [x, y, z, rx, ry, rz] (meters + axis-angle).
# Fields <= 0 use node defaults, except scale: < 0 uses the node default.
float64[6] pose
float64 time
float64 lookahead_time
float64 gain
float64 scale
float64 min_interval
