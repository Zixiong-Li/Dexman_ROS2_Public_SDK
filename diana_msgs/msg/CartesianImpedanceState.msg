# End-effector impedance state. error and wrench are in the current end-effector frame.
# error: [x, y, z, rx, ry, rz] meters and radians, before clamps.
# Rotation is a rotation vector about the current tool axes, not Euler angles.
# wrench: [fx, fy, fz, mx, my, mz] N and N·m, after error and wrench clamps.
# torque: 7 additional joint torques sent through sendTorque_rt, N·m.
float64[6] error
float64[6] wrench
float64[7] torque
float64[6] stiffness
float64[6] damping
bool running
