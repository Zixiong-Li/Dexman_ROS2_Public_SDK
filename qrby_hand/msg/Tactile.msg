# One tactile snapshot from the five fingertip sensors.
std_msgs/Header header
# Normalized per-finger sums (thumb, index, middle, ring, pinky).
float64[5] finger_sum
# 5 fingers × 16 taxels, big-endian uint16 as received.
uint16[80] raw
# Measured motor angles in protocol degrees (0–90); falls back to the last command if feedback is disabled.
float64[6] angles
