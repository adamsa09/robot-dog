#align(center)[
    = Quadruped Robot Dog: Leg v2 Math
    == Adam Sarhan
    Double-parallelogram leg, as implemented in `lib/IK/IK.cpp` (`IKParallelogram`)
    #v(1cm)
]

== Leg geometry
Both leg servos sit at the top of the leg. The upper link $L_8$ turns about the
servo pivot $S$, and the lower link $L_10$ ends at the foot. The double
parallelogram carries the lower link's angle up to the crank $L_1$, so the knee
is driven from the top of the leg.

// TODO (Adam): add a labelled sketch from Onshape: pivot S, links L1, L8, L10,
// foot (x, z), and the angles phi_1, phi_8, psi.

#table(
  columns: (auto, auto, 1fr),
  align: (center, right, left),
  table.header([*Symbol*], [*Value (mm)*], [*Role*]),
  [$L_8$],  [115.718], [Upper link, from the servo pivot $S$],
  [$L_10$], [108.55],  [Lower link, to the foot],
  [$L_1$],  [35],      [Crank that sets the knee through the parallelogram],
  [$(x_S, z_S)$], [(22.486, 35.505)], [Servo pivot $S$ in the leg frame],
)

The other links ($L_2$ to $L_7$, $L_9$) form the parallelogram. They don't
appear in the IK, because a parallelogram keeps opposite links parallel.

#pagebreak()

== Inverse Kinematics
Solving for the servo angles $theta_2$ and $theta_3$ when the foot position
$(x, z)$ is known.

1. Foot relative to the servo pivot\
$Delta x = x - x_S, quad Delta z = z - z_S, quad r^2 = Delta x^2 + Delta z^2$

2. Reachability\
$|L_8 - L_10| <= r <= L_8 + L_10 quad => quad 7.17 "mm" <= r <= 224.27 "mm"$\
Outside this range the firmware returns `false` and leaves the servos where they are.

3. Knee angle $psi$ (between $L_8$ and $L_10$) #h(1fr) Law of cosines\
$cos psi = frac(r^2 - L_8^2 - L_10^2, 2 L_8 L_10)$, clamped to $[-1, 1]$\
$psi = -cos^(-1)(cos psi)$ #h(1fr) negative root: the knee bends backward

4. Upper link angle $phi_8$ #h(1fr) Two-link IK\
$phi_8 = "atan2"(Delta z, Delta x) - "atan2"(L_10 sin psi, thick L_8 + L_10 cos psi)$

5. Crank angle $phi_1$ #h(1fr) Parallelogram transfer\
$phi_1 = phi_8 + psi - 90 degree$\
$phi_8 + psi$ is the lower link's absolute angle, and the parallelogram holds
$L_1$ at a fixed $90 degree$ to it.

6. Servo angles\
Each servo reads $135 degree$ at a reference pose ($L_1$ pointing left, so
$phi_1 = 180 degree$; $L_8$ pointing right, so $phi_8 = 0 degree$). With
$"wrap"$ bringing an angle into $(-180 degree, 180 degree]$ and
$sigma = plus.minus 1$ for the servo's direction:

$theta_2 = 135 degree + sigma_2 dot "wrap"(phi_1 - 180 degree)$

$theta_3 = 135 degree + sigma_3 dot "wrap"(phi_8)$

The servos have a $270 degree$ range, so any result outside $[0 degree, 270 degree]$ is rejected.

=== Worked example: standing pose $(115, -135)$
#table(
  columns: (auto, 1fr),
  align: (left, left),
  [$Delta x, Delta z$], [$92.51, -170.51$ mm],
  [$r$], [$193.99$ mm (reachable)],
  [$cos psi$, $psi$], [$0.497$, $-60.27 degree$],
  [$phi_8$], [$-32.44 degree$],
  [$phi_1$], [$-182.72 degree$],
  [$theta_2$, $theta_3$], [$132.28 degree$, $102.56 degree$],
)

#pagebreak()
== Gait
A trot: diagonal legs (front left with rear right, front right with rear left)
move together, half a cycle apart from the other pair. Each foot follows four
keyframes, with linear interpolation between them.

#table(
  columns: (auto, auto, auto, auto, auto),
  align: (center, center, center, center, left),
  table.header([$P$], [*Phase* $phi$], [*$(x, z)$ mm*], [*$theta_2, theta_3$*], [*Description*]),
  [0], [0],    [(115, -135)], [132.3°, 102.6°], [Foot on the ground],
  [1], [0.125], [(115, -90)],  [123.5°, 125.5°], [Lifted],
  [2], [0.375], [(0, -90)],    [66.8°, 87.6°],   [Lifted, swung forward],
  [3], [0.50], [(0, -135)],   [86.0°, 75.9°],   [Back on the ground],
)

=== Linear interpolation
Given the leg phase $phi_"leg"$, keyframes $P_i$ and $P_j$ are chosen so that
$phi_i <= phi_"leg" < phi_j$, and

$alpha = frac(phi_"leg" - phi_i, phi_j - phi_i), quad
x = x_i + alpha (x_j - x_i), quad z = z_i + alpha (z_j - z_i)$

The segment from $P_3$ back to $P_0$ wraps the cycle by using
$phi_j^* = phi_0 + 1$, and $phi_"leg" + 1$ when $phi_"leg" < phi_0$.

=== Phase
$Delta phi = frac(Delta t_"ms", T_"period") dot s, quad
phi_(k+1) = (phi_k + Delta phi) mod 1, quad
phi_"leg" = (phi + "offset"_"leg") mod 1$

with $T_"period" = 2000$ ms, $s in [0, 3]$ from the PS5 left stick, and offsets
of 0 for front left and rear right, 0.5 for front right and rear left.
