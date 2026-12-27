# BIOBUZZ Field and Robot Coordinates

## Official game reference

These notes were checked against the official
[BIOBUZZ Competition Manual](https://ftc-resources.firstinspires.org/ftc/game)
(Version TU15, updated December 24, 2026), especially Figures 9-2, 9-3, and
10-1 and rules G417 / the PARK scoring criteria. The manual's field drawing
places the Blue and Red ALLIANCE AREAS on opposite sides and their GARDENS in
opposite corners. Confirm event-specific field setup and the physical robot
dimensions before using any autonomous target.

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

Starts are inside the field, at the Blue/Red wall, with the robot facing
toward the field center. The chassis center is half its 42 cm length from the wall, so the chassis edge
touches the wall. The Blue and Red poses are exact reflections through the
field center; matching position numbers refer to matching mirrored locations.

| Position | Blue `(X, Y, heading)` | Red `(X, Y, heading)` |
| --- | --- | --- |
| 1 | `(161.88, -121.92, 180°)` | `(-161.88, 121.92, 0°)` |
| 2 | `(161.88, -116.84, 180°)` | `(-161.88, 116.84, 0°)` |
| 3 | `(161.88, -111.76, 180°)` | `(-161.88, 111.76, 0°)` |
| Unknown | Position 2 | Position 2 |

Position numbers are identifiers, not left/right descriptions. Measure the
robot's actual center and heading before relying on an initialized odometry
pose; setting a pose does not localize the robot.

## Field feature reference points

These are field-coordinate reference points, not robot driving targets. A
GARDEN is a tape-defined zone (not a single physical object):

| Element | Center `(X, Y)` cm |
| --- | --- |
| Blue hive cell | `(32.41, -23.88)` |
| Red hive cell | `(-32.41, 23.88)` |
| Blue flower | `(182.88, -58.93)` |
| Red flower | `(-182.88, 58.93)` |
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
| Blue/Red hive | `(90.2, -66.4, 143.6°)` | `(-90.2, 66.4, 323.6°)` |
| Blue/Red flower | `(122.88, -58.93, 0°)` | `(-122.88, 58.93, 180°)` |
| Blue/Red garden | `(152.4, 152.4, 90°)` | `(-152.4, -152.4, 270°)` |
| Audience-wall flower | `(58.93, -122.88, 270°)` | — |
| Far-wall flower | `(-58.93, 122.88, 90°)` | — |

The garden staging poses are `(152.4, 152.4, 90°)` for Blue and its mirror for
Red. The auto-park targets are `(161.88, -151.13, 180°)` for Blue and
`(-161.88, 151.13, 0°)` for Red. Park means at least part of the ROBOT is in
its alliance LOADING ZONE; the pose is chosen within the zone shown in Figure
9-2. These are robot-center targets, not coordinates published as exact robot
poses in the manual.

The auto-drive routines stop and report a failed waypoint, obstruction, or
odometry fault. The Garden and park paths are approximate and must be tested
at low speed on the team's physical field before competition use.

The manual defines each GARDEN as a tape-marked scoring zone approximately
23 in. by 2 in.; it is not a solid field obstacle. The HIVE structure and
FLOWERS are physical obstacles in the path checker's simplified model.
G417 prohibits ROBOTS from manipulating the HIVE; a HIVE TIP must result from
launching scoring elements into an upward-facing CELL. D-pad Down is therefore
only a driver-coach-confirmed state update, never a command to contact the
HIVE.

The manual does not specify robot-specific shooting poses. The four launch
poses per alliance remain unconfigured in `RobotConstants.java`: two for the
initial HIVE orientation and two for the orientation after a confirmed tip.
Measure and enter those poses on the actual field before using D-pad Up.

## Obstacle estimates

The path checker uses circular approximations centered on the field elements:

| Obstacle | Center `(X, Y)` cm | Radius |
| --- | --- | --- |
| Hive frame | `(0, 0)` | 65 cm |
| Each flower | Its center above | 15.24 cm |

Robot clearance is based on the 42 × 44 cm chassis and an additional 10.16 cm
margin. These simplified obstacle estimates are conservative and are not a
substitute for checking the actual field layout and robot mechanism envelope.
`RobotConstants.java` is the source of truth for code coordinates and
dimensions.
