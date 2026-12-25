#align(center)[
    = Quadruped Robot Dog: Leg v2 3D Math
    == Adam Sarhan
    Sideways (ab/ad) axis, as implemented in `lib/IK/IK.cpp` (`IKParallelogram3D`)
    #v(1cm)
]

== Leg geometry
The whole leg swings sideways about the carbon fiber rod, driven by a third servo
through a timing belt. This adds a sideways foot coordinate $y$ and a servo angle
$theta_1$. The $(x, z)$ math inside the leg is unchanged: see `report-leg-v2.pdf`.

The origin is the bottom servo's shaft, in the plane of the foot, with the leg straight
down. $x$ and $z$ are the same as before. $y$ is sideways, positive away from the body.

#table(
  columns: (auto, auto, 1fr),
  align: (center, right, left),
  table.header([*Symbol*], [*Value*], [*Role*]),
  [$(y_A, z_A)$], [(-20.5, 105) mm], [Rod center $A$, the axis the leg swings about (`s1_y`, `s1_z`)],
  [$d = -y_A$], [20.5 mm], [Sideways distance from the rod to the plane of the foot],
  [$T_"servo"$, $T_"leg"$], [40, 40], [Teeth on the two belt pulleys],
)

// Front view of a left leg. Not to scale: d and the swing are drawn larger than real.
#let sketch = {
  let S = 0.29mm            // drawing scale
  let ox = 22mm             // rod center on the page
  let oy = 12mm
  let d = 62
  let h = 200
  let a = 20deg
  let pt(y, z) = (ox + y * S, oy - z * S)
  let rot(y, z) = (y * calc.cos(a) - z * calc.sin(a), y * calc.sin(a) + z * calc.cos(a))
  let seg(p, q, ..s) = place(line(start: pt(..p), end: pt(..q), ..s))
  let dot(p, r, ..s) = { let c = pt(..p); place(dx: c.at(0) - r, dy: c.at(1) - r, circle(radius: r, ..s)) }
  let lab(p, body) = { let c = pt(..p); place(dx: c.at(0), dy: c.at(1), body) }
  let A = (0, 0)
  let K = rot(d, 0)
  let P = rot(d, -h)
  box(width: 78mm, height: 76mm, {
    set text(size: 9pt)
    set align(left)
    let gray-dash = (paint: gray, thickness: 0.8pt, dash: "dashed")
    let thin = (paint: blue, thickness: 0.7pt, dash: "dotted")
    // straight down
    seg(A, (d, 0), stroke: gray-dash)
    seg((d, 0), (d, -h), stroke: gray-dash)
    dot((d, -h), 1mm, fill: white, stroke: gray)
    // foot offsets from the rod
    seg(A, (0, P.at(1)), stroke: thin)
    seg((0, P.at(1)), P, stroke: thin)
    // swung leg
    seg(A, K, stroke: 1.4pt)
    seg(K, P, stroke: 1.4pt)
    dot(A, 1.6mm, fill: white, stroke: 1.2pt)
    dot(P, 1.2mm, fill: black)
    lab((-26, 12), $A$)
    lab((22, 36), $d$)
    lab((K.at(0) * 0.5 + P.at(0) * 0.5 + 8, -78), $|h|$)
    lab((P.at(0) + 9, P.at(1) + 8), $(y, z)$)
    lab((-36, -80), text(blue, $Delta z$))
    lab((20, P.at(1) + 18), text(blue, $Delta y$))
    lab((d + 7, -118), $phi_A$)
    lab((d - 25, -h - 8), text(gray, size: 8pt)[straight down])
  })
}
#figure(sketch, caption: [Left leg seen from the front of the dog, not to scale. The body is on the left.])

#pagebreak()

== Inverse Kinematics
Solving for $theta_1$, $theta_2$ and $theta_3$ when the foot position $(x, y, z)$ is known.

1. Foot relative to the rod\
$Delta y = y - y_A, quad Delta z = z - z_A$

2. Height of the foot in the leg's own plane, $h$ #h(1fr) Pythagorean theorem\
$h = -sqrt(Delta y^2 + Delta z^2 - d^2)$\
Swinging the leg doesn't change the distance from the rod to the foot. $d$ is fixed by
the design, so the rest of that distance is $h$. It is negative because the leg hangs
below the rod. If the value under the root is negative, the foot can't be reached.

3. Swing angle $phi_A$, positive outward\
$phi_A = "wrap"("atan2"(Delta z, Delta y) - "atan2"(h, d))$\
This is the direction to the foot now, minus its direction with the leg straight down.

4. Travel limits\
$-20 degree <= phi_A <= 45 degree$\
In the CAD model, the leg starts to hit the hip servo plate between $20 degree$ and $25 degree$ inward.

5. Servo angle $theta_1$ #h(1fr) Belt ratio\
$theta_1 = 135 degree + sigma_1 dot phi_A dot frac(T_"leg", T_"servo")$\
The servo reads $135 degree$ with the leg straight down. Both pulleys have 40 teeth, so
$1 degree$ of servo turns the leg $1 degree$.

6. Remaining angles #h(1fr) 2D leg IK\
$(theta_2, theta_3) = "IK"_"2D" (x, z'), quad z' = h + z_A$\
$z'$ is the foot height the leg sees in its own tilted plane. $"IK"_"2D"$ is
`IKParallelogram`, explained in `report-leg-v2.pdf`.

When $y = 0$, $h = Delta z$, so $phi_A = 0$ and $z' = z$, and the result is the 2D one.

If any step fails, the firmware returns `false` and leaves the servos where they are.

=== Servo direction
The ab/ad servos face each other front to back and are mirrored left to right, so each
leg has its own $sigma_1$.

#table(
  columns: (auto, auto, auto, auto),
  align: center,
  table.header([*Front left*], [*Front right*], [*Rear left*], [*Rear right*]),
  [$-1$], [$+1$], [$+1$], [$-1$],
)

#pagebreak()

== Forward check
Turning the servo angles back into a foot position. With
$phi_A = sigma_1 dot (theta_1 - 135 degree) dot frac(T_"servo", T_"leg")$ and $x$, $z'$ from the
2D leg:

$y = y_A + d cos phi_A - (z' - z_A) sin phi_A$

$z = z_A + d sin phi_A + (z' - z_A) cos phi_A$

=== Worked example: front left foot at $(20, 60, -135)$
#table(
  columns: (auto, 1fr),
  align: (left, left),
  [$Delta y, Delta z$], [$80.5, -240$ mm],
  [$h$], [$-252.31$ mm],
  [$phi_A$], [$-71.46 degree - (-85.35 degree) = 13.90 degree$ (outward)],
  [$z'$], [$-147.31$ mm],
  [$theta_1$], [$135 degree - 13.90 degree = 121.10 degree$],
  [$theta_2$, $theta_3$], [$97.51 degree$, $78.33 degree$],
)

For comparison, $(20, 0, -135)$ gives $theta_1 = 135 degree$, $theta_2 = 92.07 degree$, $theta_3 = 83.13 degree$.
Moving the foot out at the same height makes the leg reach $12.31$ mm further, which is why
$theta_2$ and $theta_3$ change too.
