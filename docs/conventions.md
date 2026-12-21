# Conventions

This document is the single source of truth for frames, signs and units in the simulator. If code and this document disagree, one of them is a bug.

## Decision

- The simulation core (math, physics, drone, control, sensors, environment) uses a Z-up, forward-left-up convention. This is "Option A".
- The renderer uses the same convention directly, so no conversion is needed for drawing.
- Conversion to PX4's NED/FRD convention happens in exactly one place: a future PX4 adapter (Phase 2). Nothing else in the code base is allowed to convert conventions.

## Units

SI units everywhere: metres, seconds, kilograms, newtons, radians (degrees only for display or user input).

## Frames

**World frame W**
- Right-handed, fixed to the ground, treated as inertial.
- X = forward, Y = left, Z = up.
- Gravity as an acceleration: g_W = (0, 0, -9.81) m/s^2.
- Altitude = +z.

**Body frame B**
- Right-handed, attached to the drone, origin at the centre of mass.
- X = toward the nose, Y = toward the drone's left, Z = up through the top of the airframe (FLU).
- Total rotor thrust acts along body +Z.
- Motors sit at 45, 135, 225 and 315 degrees from +X towards +Y (FL, RL, RR, FR). Arm length 0.225 m.

For a level hover with mass m: gravity force = (0, 0, -m*g), thrust force = (0, 0, +m*g), so T = m*g.

## Pose

The pose of the drone is two things:
- p_W: position of the body origin, in world coordinates (m).
- R_WB: 3x3 rotation matrix that turns body coordinates into world coordinates.

Transforming a free vector (velocity, force, direction): v_W = R_WB * v_B.
Transforming a point fixed to the drone: p_W = p_drone_W + R_WB * p_B.

Reading R_WB:
- Columns are the body axes written in world coordinates.
- Rows are the world axes written in body coordinates.
- R_WB is orthonormal with determinant +1, and its inverse is its transpose: R_BW = R_WB^T.

## Naming rule

Every vector and matrix carries its frame in its name: p_W, v_B, R_WB.
R_WB means "turns B-coordinates into W-coordinates".
Subscripts must chain: R_WB * R_BC = R_WC, and R_WB * v_B = v_W. If the letters next to each other don't match, it is a bug.
Never mix numbers from different frames in one expression (for example, never add a W vector and a B vector).

## Rotation signs

- Positive rotation about an axis follows the right-hand rule: thumb along the axis, fingers curl in the positive direction. Seen from the tip of the axis looking at the origin, it is counter-clockwise.
- The axes cycle X -> Y -> Z -> X. A positive rotation about an axis moves the next axis toward the one after it.

In our convention:
- Roll (about X, forward): positive = right side down.
- Pitch (about Y, left): positive = nose DOWN.
- Yaw (about Z, up): positive = counter-clockwise seen from above (nose turns left).

## Euler angles

- Sequence: ZYX (yaw, then pitch, then roll, about the moving body axes).
  R_WB = Rz(yaw) * Ry(pitch) * Rx(roll)
- Angles in radians in code (degrees only for display or user input).
- Ranges: roll and yaw in (-pi, pi], pitch in [-pi/2, pi/2].
- Signs: positive roll = right side down, positive pitch = nose DOWN, positive yaw = counter-clockwise from above.
- Nose axis in the world: nose_W = (cos(yaw)cos(pitch), sin(yaw)cos(pitch), -sin(pitch)).
- Euler angles are for input, display and logging only. They are never the stored orientation.
- Gimbal lock: at pitch = +-90 degrees, roll and yaw cannot be separated (only their difference or sum is defined). Extracting angles there is unreliable; ToEulerZYX sets roll = 0 and puts the remaining rotation into yaw.

## Quaternions

- Hamilton convention, component order (w, x, y, z), double precision.
- q_WB represents the same rotation as R_WB: v_W = Rotate(q_WB, v_B).
- Identity quaternion is (1, 0, 0, 0). Orientation quaternions always have unit length; normalize after every integration step.
- Product: q_WC = q_WB * q_BC. The rightmost quaternion is applied first (same rule as matrices).
- q and -q are the same orientation. Never compare quaternions with ==; use a "same rotation" check that accepts q or -q.
- The stored orientation of the drone is a quaternion. Euler angles are for input, display and logging only. Matrices are computed on demand (for example for rendering).
- Other libraries: DirectXMath stores quaternions as (x, y, z, w) and uses row-vector multiplication order. PX4's attitude quaternion is (w, x, y, z) Hamilton and rotates FRD body vectors into the NED world. All such conversions happen only at the boundaries (renderer, PX4 adapter).


## PX4 conventions (for the future adapter)

| | PX4 | Ours |
|---|---|---|
| World | NED (North, East, Down) | X forward, Y left, Z up (ENU-like) |
| Body | FRD (Forward, Right, Down) | FLU (Forward, Left, Up) |
| Gravity (acceleration) | (0, 0, +9.81) | (0, 0, -9.81) |
| Altitude | -z | +z |
| Thrust direction | body -Z | body +Z |
| Positive roll | right side down | right side down (same) |
| Positive pitch | nose UP | nose DOWN (opposite) |
| Positive yaw | clockwise from above | counter-clockwise from above (opposite) |

The same physical tilt therefore has a different sign in each convention. Example: a nose-up tilt that PX4 reports as +10 degrees is -10 degrees about our Y axis.

Conversion of vectors (change of basis, the drone does not move):

- FRD -> FLU: (x, y, z) -> (x, -y, -z). Matrix diag(1, -1, -1). Determinant +1. It is its own inverse, so FLU -> FRD uses the same matrix.
- NED -> ENU: (n, e, d) -> (e, n, -d). Matrix [0 1 0; 1 0 0; 0 0 -1]. Determinant +1. Also its own inverse.

Both determinants are +1: each is a proper rotation, not a mirror. Any conversion with determinant -1 is a bug (for example flipping only one axis).

Converting an orientation involves both the world change (NED/ENU) and the body change (FRD/FLU):

- R_ENU_FLU = C_ENU_NED * R_NED_FRD * C_FRD_FLU, with C_ENU_NED = [0 1 0; 1 0 0; 0 0 -1] and C_FRD_FLU = diag(1, -1, -1).
- World conversion on the left, body conversion on the right. They are different matrices; never use the same one on both sides.
- The reverse direction has the same shape, because both matrices are their own inverse.
- Quaternions are converted through the matrix.
- In the simulator, "forward" in the world frame means East. A PX4 level drone facing North is Rz(90 degrees) in our world.
- For a PX4 orientation with Euler angles (yaw psi, pitch theta, roll phi) in ZYX order, ours are: yaw = 90 deg - psi, pitch = -theta, roll = phi.
- Angular velocity converts like an ordinary vector because both conversions have determinant +1.
- Code: src/math/FrameConversion.h. Only the PX4 adapter may include it.

## Math library notes (DirectXMath)

- DirectXMath is row-vector: v' = v * M. We upload transposed matrices and HLSL uses mul(float4(pos, 1), M).
- The 3x3 rotation block of a DirectXMath matrix is the TRANSPOSE of our R_WB (the column-vector textbook form used in this document). Conversions between the two must be explicit and happen in one place.
- Rendering uses right-handed matrices with the rasterizer set to FrontCounterClockwise = TRUE.
- The sim core and math module must not depend on DirectX types. Only the graphics module may know DirectX.

## Why we chose this

1. One conversion point. Everything in the simulator is Z-up/FLU, and the only conversion lives in the PX4 adapter, instead of being spread across the renderer, sensors and controller.
2. Everything already built (orbit camera, grid, axes, drone model, gravity) is Z-up/FLU. Switching to NED/FRD would mean rework for no gain.
3. Easier to reason about while learning: climbing is +z, gravity is negative, and a sign error is easy to spot.
4. Common practice: simulators such as Gazebo and ROS use Z-up (ENU/FLU), with the PX4 bridge converting to NED/FRD at the boundary.

Performance is not a reason: a single extra matrix multiply per frame would be negligible either way.

## Known risk and mitigation

Risk: the PX4 adapter must convert every message in both directions (sensors out, commands and state back). A forgotten or one-way conversion causes silent sign errors such as a flipped pitch.

Mitigation:
- All conversions live in one small module, used only by the adapter.
- Unit tests: each conversion matrix has determinant +1; converting FRD -> FLU -> FRD returns the original vector; a nose-up tilt converts to the expected sign of pitch.

## Still to decide

None at the moment.
