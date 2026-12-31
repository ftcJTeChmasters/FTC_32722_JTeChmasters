# BIOBUZZ Field and Robot Coordinates

## Official game reference

These notes were checked against the official
[BIOBUZZ Competition Manual](https://ftc-resources.firstinspires.org/ftc/game)
(Version TU15, updated December 24, 2026), especially Figures 9-2, 9-3, and
10-1, Figure 11-1, rule G304, rule G417, and the PARK scoring criteria.
Figures 9-2 and 9-3 show the LOADING ZONES on opposite alliance walls, one
tile row in from opposite ends of those walls. The Red zone is near the far
wall; the Blue zone is near the audience wall. Figure 11-1 gives examples of
legal starting locations, not three official numbered presets. Confirm the
event's tape and physical robot dimensions before using any autonomous target.

## Coordinate convention

All code poses use centimeters and degrees. The origin `(0, 0)` is the field
center; `+X` points to the Blue wall, `+Y` points to the far wall, and heading
`0°` points along `+X`. Headings increase counter-clockwise: `90°` is `+Y`,
`180°` is `-X`, and `270°` is `-Y`.

Every robot pose `(x, y, heading)` identifies the **center of the chassis**,
not a wheel, bumper, or game element. The robot is 42 cm long along its
forward axis and 44 cm wide. The code uses these dimensions when checking
field edges and obstacle clearance.

The field is 365.76 cm square, with walls at `X = ±182.88 cm` and
`Y = ±182.88 cm`.

## Robot start poses

The manual does not define three numbered start coordinates. G304 requires a
starting ROBOT to be fully on its own ALLIANCE side, touching a FIELD perimeter
wall, and outside the LOADING ZONE, among other requirements. These
team-selected presets use three different examples of legal wall placements.
Positions 1 and 2 touch the alliance wall; Position 3 touches the far wall for
Blue and audience wall for Red. Each chassis center is offset from its chosen
wall by half its dimension perpendicular to that wall. Blue and Red poses are
reflections through the field center; matching position numbers refer to the
corresponding mirrored locations.

| Position | Blue `(X, Y, heading)` | Red `(X, Y, heading)` |
| --- | --- | --- |
| 1 | `(161.88, 121.92, 180°)` | `(-161.88, -121.92, 0°)` |
| 2 | `(161.88, 0, 180°)` | `(-161.88, 0, 0°)` |
| 3 | `(90, 161.88, 270°)` | `(-90, -161.88, 90°)` |
| Unknown | Position 2 | Position 2 |

Position numbers are team identifiers, not official manual labels. Measure
the robot's actual center and heading before relying on an initialized
odometry pose; setting a pose does not localize the robot.

## Loading zones and auto-park targets

The official figures show the Red LOADING ZONE against the Red wall about one
tile row below the far wall, and the Blue LOADING ZONE against the Blue wall
about one tile row above the audience wall. Each is approximately 23 in. along
the wall by 11 in. into the FIELD. In this coordinate convention, their
approximate spans are:

| Zone | X (inches) | Y (inches) |
| --- | --- | --- |
| Red | `-72` to `-61` | `+24` to `+48` |
| Blue | `+61` to `+72` | `-48` to `-24` |

These are field-diagram estimates; follow the event's actual tape. The
configured auto-park robot-center targets are Blue `(140, -110, 180°)` and Red
`(-140, 110, 0°)` in centimeters/degrees. With the configured 42 × 44 cm
chassis footprint, part of the robot reaches into its Loading Zone at the
target. The target is not an official coordinate and reaching it does not
guarantee scoring.

## Field feature reference points

These are field-coordinate reference points, not robot driving targets. A
GARDEN is a tape-defined zone (not a single physical object):

| Element | Center `(X, Y)` cm |
| --- | --- |
| Blue hive cell | `(32.41, -23.88)` |
| Red hive cell | `(-32.41, 23.88)` |
| Blue flower | `(182.88, 58.93)` |
| Red flower | `(-182.88, -58.93)` |
| Audience-wall flower | `(58.93, -182.88)` |
| Far-wall flower | `(-58.93, 182.88)` |
| Blue garden reference | `(152.4, 182.88)` |
| Red garden reference | `(-152.4, -182.88)` |
| Field center | `(0, 0)` |

## Safe robot-center staging poses

Waypoint poses are offset from the field element centers to keep the complete
robot footprint and configured clearance outside the obstacle estimates.
They are staging points, not scoring/contact poses.

| Staging point | Blue/field pose `(X, Y, heading)` cm/degrees | Mirrored pose |
| --- | --- | --- |
| Blue/Red hive | `(113.3, -83.4, 143.6°)` | `(-113.3, 83.4, 323.6°)` |
| Blue/Red flower | `(122.88, 58.93, 0°)` | `(-122.88, -58.93, 180°)` |
| Blue/Red garden | `(152.4, 152.4, 90°)` | `(-152.4, -152.4, 270°)` |
| Audience-wall flower | `(58.93, -122.88, 270°)` | — |
| Far-wall flower | `(-58.93, 122.88, 90°)` | — |

The garden staging poses are `(152.4, 152.4, 90°)` for Blue and its mirror for
Red. Auto-park targets are robot-center targets near the Loading Zone, not
start poses or coordinates published by the manual.

Intermediate route points are passed through; auto-drive stops at the final
target or reports an obstruction, timeout, or odometry fault. The route
planner uses the simplified obstacle geometry below and does not provide a
live map. Garden and park paths must be tested on the team's physical field.

The manual defines each GARDEN as a tape-marked scoring zone approximately
23 in. by 2 in.; it is not a solid field obstacle. Section 9.6 and Figures
9-7/9-8 describe the central HIVE frame as two triangular side supports joined
by a crossbar, with an overall width of 49.46 in. (125.65 cm) and a base depth
of 38.95 in. (98.95 cm). The field diagrams show its paired supports as left/right bars, not a square.
The path checker models those bases as two long capsules, positioned within
the manual's overall frame width and base depth. Each capsule uses a 10.16 cm
diameter approximation; collision checks expand it by the robot's
circumscribed radius and the configured clearance. This leaves the gap between
the supports available when the robot footprint fits. The capsule geometry is
an approximation of the supports, not a model of their full 3D shape or the
crossbar. FLOWERS are also physical obstacles in the path checker's simplified
model.
G417 prohibits ROBOTS from manipulating the HIVE; a HIVE TIP must result from
launching scoring elements into an upward-facing CELL.
![D-pad down](media/button-dpad-down.svg) is therefore
only a driver-coach-confirmed state update, never a command to contact the
HIVE.

The manual does not specify robot-specific shooting poses. The four launch
poses per alliance remain unconfigured in `RobotConstants.java`: two for the
initial HIVE orientation and two for the orientation after a confirmed tip.
Measure and enter those poses on the actual field before using
![D-pad up](media/button-dpad-up.svg).

## Obstacle estimates

The path checker checks the two HIVE support capsules and uses circular
approximations for the FLOWERS:

| Obstacle | Modeled geometry |
| --- | --- |
| HIVE support bases | Two capsules at `X = ±57.73 cm`, from `Y = -44.39` to `+44.39 cm`, each with a 5.08 cm radius |
| Each FLOWER | Circle at its center above, radius 15.24 cm |

Collision checks add the robot's 30.41 cm circumscribed radius and an additional
10.16 cm margin. The planner searches for a detour when a straight segment is
blocked; it reports failure when no path can be found. The approximations do
not guarantee clearance; check the actual field layout and robot mechanism
envelope.
`RobotConstants.java` is the source of truth for code coordinates and
dimensions.

## Virtual-wall zones

The separate virtual-wall model is configured in
[`VirtualWallConfig.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/VirtualWallConfig.java).
It includes four field-boundary lines, rectangular approximations of the two
HIVE support bases, and polygonal approximations of the four FLOWERS. The
playback file stores this same zone list so the viewer draws the geometry that
was active during the run.

Unlike the autonomous route checker's circumscribed-radius approximation, the
virtual-wall limiter calculates the support of the oriented 42 by 44 cm robot
rectangle against each zone. Its speed-scaled stopping envelope slows the
command as clearance decreases, then removes only the inward component of
translation. Tangential motion and motion away from an obstacle are retained.
The configured clearance currently matches the 10.16 cm path-planner margin.

The limiter is active only when odometry state is `OK` (sensors reliable and
absolute pose valid). A translation jump or frozen-pod detection marks
`POSE_INVALID (REL)` and disables virtual walls, position hold, and auto-drive
while keeping IMU heading and field-relative drive active. Transient sensor or
IMU glitches auto-recover into `POSE_INVALID (REL)` after `5` good samples. In
shared TeleOp, hold ![Hold Square button](media/button-square-hold.svg) for
`GAMEPAD_SECOND_FUNCTION_HOLD_MS` (default 1000 ms) to toggle the
odometry-functions bypass; this leaves `POSE_INVALID` untouched. Hold
![Hold Triangle button](media/button-triangle-hold.svg) for the same duration
to toggle traction control.

`TeleOp - Blue Start Pos Unk` and `TeleOp - Red Start Pos Unk` start in
`POSE_INVALID (REL)` until verified by a clean corner check.

Hold ![Hold Cross button](media/button-cross-hold.svg) for the configured
`GAMEPAD_SECOND_FUNCTION_HOLD_MS` duration
(default 1000 ms; with sticks released, no E-stop, bypass off, and no active
launch or auto-drive) to run a bounded two-axis low-power corner check outside
virtual walls and traction control, then sets the pose to the alliance park
corner (Blue `(161.88, -160.88, 180°)` at the Blue/audience corner, Red
`(-161.88, 160.88, 0°)` at the Red/far corner). Only a clean check clears
`POSE_INVALID`; otherwise status stays `POSE_INVALID (REL)`.
![Circle button](media/button-circle.svg), stick
input, or E-stop cancels the check without overwriting the pose.

Hold ![Hold Circle button](media/button-circle-hold.svg) for the same duration
to mark the current absolute pose `POSE_INVALID (REL)`; absolute navigation
remains blocked until a clean ![Hold Cross button](media/button-cross-hold.svg)
corner check verifies and resets the pose.

The shared autonomous OpModes start the launch sequence, then route to the
alliance park target even if a non-critical launch step fails, targeting
completion by 30 seconds. With `AUTO_PARK_DEADLINE_ENABLED`, they stop the
launch sequence early enough to reserve the estimated park travel time and
margin. TeleOp has a separate `TELEOP_PARK_DEADLINE_ENABLED` setting and
120-second deadline. Auto-drive ETA uses measured movement once available; its
initial speed and turn-rate estimates are tunable in `RobotConstants.java`.
