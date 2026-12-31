# Atomic 2027 arm command, stamped at receipt on the rover.
builtin_interfaces/Time stamp
uint8 STOP=0
uint8 JOINT=1
uint8 CARTESIAN=2
uint8 mode
# JOINT: J1 (m/s), J2..J5 (rad/s), J6 open rate (rad/s).
# CARTESIAN: base X,Y,Z (m/s), pitch, axial roll, J6 open rate (rad/s).
float64[6] rates
