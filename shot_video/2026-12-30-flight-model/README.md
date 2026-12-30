# Flight model for the 73 mm ball, from 20 filmed balls (V1 2026-12-29, V2 2026-12-30)

    acceleration = gravity (9.81 m/s2 down) - 0.062 * v * V - 0.041 * v^2 * (unit vector at right angles to the flight, upward side)

v = speed (m/s), V = velocity. Fitted together to 20 balls in 5 volleys (drag 1.57e-3 +-0.16e-3 /in, lift -1.03e-3 +-0.05e-3 /in).
The second term is a small DOWNWARD pull; it may be partly camera scale error. Drag only: 1.71e-3 /in (0.067 /m).
Mass isn't needed or known; IF the ball is 25 g the drag coefficient is about 0.6.

V2 with grip: ball speed at 16 in height = 0.408 x wheel setting, launch angle = hood - 7 deg (2 volleys, 70 in, hood 65 only).
Aim: ball centre 59 in high 4 in before the goal position. Taken as in: 54.4 (clears the lip) to 63 in (highest that scored; 68 missed).

Hold-out test (fit on four volleys, first 0.28 s of each ball of the fifth, predict the rest): results/qh*.txt.
Tables: results/tables.txt. Scripts read the tracks from the working folder of that day, so they are a record, not a tool.
Hood-free tables assume the ball speed ratio and the 7 deg offset hold at other hood angles: NOT tested.
