# Arm v2: a tube upper arm with every arm motor held at both ends (prototype)

Status: prototype on a branch, in simulation and CAD only. It replaces the arm's structure; the
motors, joint axes, ranges and link lengths are unchanged, so the walking and tracking policies
see only the new masses.

## Why

The first arm hung each RS10P from a ring on its front face, so the motor's own output bearing
took the arm's bending: about 38 N·m at the shoulder roll and shoulder yaw in the hand-catch case
(0.5 × body weight at the palm), against a 42 N·m peak torque and no published bearing moment
rating. Its upper arm was one open strap, which bends out of its plane: 3.5 mm at the palm under a
10 N sideways load. Its plates were bonded in the strength check, with no screws between them.

## Layout

- **Shoulder roll** (roll link): the front plate on the roll motor's output; a top plate milled from
  19 mm stock with a boss under the front plate's foot (the front plate screws to it face to face,
  2 × M4 and 2 dowels); a yoke plate behind the motor on an idler (a 6805-2RS ball bearing on a
  hollow stub on the motor's rear face, its 4 × M3).
- **Shoulder yaw**: the motor hangs from the top plate by its rear face. A 7075 collar round its
  rear end carries an acetal (POM) plain bushing pressed into the upper arm's tube, so the upper
  arm is held at the motor's output (a bulkhead) and at its far end (the bushing), whatever the
  yaw angle (±150°).
- **Upper arm**: a 6061 tube, 70 × 1.5 mm, from the bushing down past the yaw motor to a plug at
  its lower end. The plug's two lugs carry two cheek plates round the elbow motor: outside, its
  front ring (stator screws, dowels, stop pins); inside, on its rear face, with the elbow's idler
  stub. A closed section, so it is stiff in bending and torsion.
- **Forearm**: two plates, the outer on the elbow output, the inner on the elbow idler, joined by a
  box-section bridge under the elbow motor (2 × M3 and a dowel) and by the wrist bracket (2 × M3
  into each), so it is a closed frame.
- **Shells**: the upper arm and forearm sleeves are front and back PETG halves joined by snap hooks
  (three a side), the upper arm's located by a peg into a hole in the tube's front.
- **Wiring**: the shoulder yaw keeps a service loop, from the roll link's clip to a window in the
  back of the tube (it turns ±150°), then down inside the tube; the elbow harness runs through
  the hollow idler stub on the elbow's axis and out through the idler's bore, so it twists rather
  than loops.

## Assembly

1. Shoulder roll link, off the robot: press the two dowels into the top plate's boss and screw
   the front plate on (2 × M4 × 16); the collar up under the top plate (4 × M3 × 8, from above);
   the yoke plate onto the top plate (2 × M4 × 10, from below); the idler into the yoke plate.
2. The shoulder yaw motor up into the collar, its rear screws through the top plate.
3. Upper arm: the bulkhead onto the yaw motor's output; press the bushing into the tube's top;
   slide the tube up over the motor onto the collar; 4 × M3 × 8 radially into the bulkhead.
4. The plug into the tube's lower end, 4 × M3 × 6 radially. The elbow motor: the outer cheek on
   its front-ring screws, the inner cheek and the stub on its rear screws; press the cheeks'
   dowels; offer the motor and cheeks up to the plug's lugs, 2 × M3 × 12 each side.
5. Forearm: the hub and outer plate on the elbow output; the idler into the inner plate and the
   inner plate over the stub; the bridge to the outer plate (2 × M3 × 14 and a dowel); the wrist
   bracket on the wrist motor's rear face, then up into both plates (2 × M3 × 10 each).
6. The roll link onto the roll motor's output, the stub and idler on the roll motor's rear.
7. The harness through the tube and the elbow stub, then the sleeves snapped on.

Every screw's straight hex-key path is checked in this order (`python -m cad.fasteners`).

## Checks

| Check | Tool | Rule |
|---|---|---|
| Strength | `python -m cad.fea --link <link>` | SF 2.2 on yield with the idlers |
| Loose idler | `python -m cad.fea --link <link> --no-idler` | SF 1.5 or better with every far-side bearing carrying nothing |
| Stiffness | `python -m cad.fea --stiffness` | the palm's deflection under 10 N, structure only |
| Fasteners | `python -m cad.fasteners` | bolt tension SF 2.2 (12.9 proof), slip or dowel shear SF 1.5, 1.5 d engagement, a 1 mm wall round each tapped hole, hex-key access |
| Snap fits | `python -m cad.covers --snaps` | PETG hook strain ≤ 3% |
| Clearance | `python -m cad.covers --check` | no shell or part contacts over every joint's range |
| Make | `python -m cad.build --check` | every milled part fits the desktop mill (the tube is bought stock) |
