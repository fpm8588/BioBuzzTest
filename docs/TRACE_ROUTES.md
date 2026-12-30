# TRACE routes and ROUTEARTIST

Each Trace is one Driver Hub autonomous (group "Competition", names "Trace 1", "Trace 2", "Trace 3"). It drives the route from its Pedro
Pathing export, like Leave and Park: **no Limelight, no avoidance, no intake or shoot** (they never touch those subsystems).
The shared code is `RouteAutoBase`; a Trace class only lists its legs.

## What a Trace does

1. INIT: builds the route and runs the same checks as Leave and Park (start rules, field walls along the WHOLE route including curves, flower
   proximity). The result is on the Driver Hub / Panels. A failed check **refuses to run** after START (the robot does not move).
2. START: follows each leg in order (power `LeaveAndPark.MAX_POWER`, timeout `LeaveAndPark.TIMEOUT_SEC`), holding the final pose.
3. Live safety: stops if the robot gets outside the walls, or is further than `RouteAutoBase.Settings.MAX_OFF_CURVE_IN` (curves, 8 in)
   or `LeaveAndPark.MAX_OFF_LINE_IN` (straight lines, 6 in) from the path it should be on. "off the path" is on the screen: drive the route
   once and set the limit a few inches above the largest value you see.
4. Blue: set `LeaveAndPark.ROTATE_180` (Panels), the same switch as every other auto. The route turns 180 degrees about the field centre.

## Trace 1

| Leg | Shape | From | To | Heading |
|---|---|---|---|---|
| 1 | line | (56, 8) | (56.1281, 19.7717) | held at 90 |
| 2 | curve, control (0, 66.6114) | (56.1281, 19.7717) | (55.7527, 126.014) | 90 to -90 |
| 3 | line | (55.7527, 126.014) | (9, 118.5154) (export: (6.9199, 118.1818)) | -90 to 0 |

### Changes from the export, and one warning

* **Leg 3 shortened.** The export ended at x = 6.92, which puts a 16 in robot's back edge 1.08 in outside the field wall, so the INIT check
  refused it. The end point is now (9, 118.5154): the same line and the same headings, 2.1 in shorter, back edge 1 in inside the wall.
  (If you use a different robot length, the end x must be at least L/2 - 0.5.)
* **Flower tower 1 (warning only).** Leg 3 crosses x = 40 at about y = 123.5; the tower is estimated at (40, 128), so the robot's body reaches it
  (the estimate is good to +/- 10 in). Look at the real field before a match.

### Simulation results (stand-in follower, real route and check code)

| Case | Result |
|---|---|
| Red, 16 in robot, checks on | passes the INIT checks, runs 3 legs, ends (9, 118.52) facing 0 |
| Blue (ROTATE_180), 16 in robot | ends (135, 25.48) facing 180 |
| The export's original end point, 16 in robot | refused at INIT (wall), robot never moves |

Real-robot behaviour (how closely the curve is followed, the "off the path" value) still has to be seen on the field.

## Trace 2

Three straight lines, exactly as exported (nothing changed).

| Leg | From | To | Heading |
|---|---|---|---|
| 1 | (57.9008, 8.0085) | (60.4355, 23.7604) | held at 90 |
| 2 | (60.4355, 23.7604) | (60.7828, 119.8323) | 90 to -90 |
| 3 | (60.7828, 119.8323) | (9.511, 119.3137) | -90 to 0 |

* Passes the INIT checks with the 16 in robot (end gap to the wall 1.5 in). It ends in the loading zone: LEAVE yes, PARK yes (78 sq in in the zone).
* **Warning: flower tower.** Leg 3 runs along y = 119.5 and passes the estimated tower at (40, 128) (red; the mirrored tower on blue), so the robot's
  body reaches it (estimate good to +/- 10 in). Look at the real field.
* **Leg 2 turns exactly 180 degrees** (90 to -90) while driving. Pedro chooses which way to turn, so the robot may spin either way; the
  route is far from the walls there, so either is fine.

## Trace 3

Four straight lines, exactly as exported (nothing changed).

| Leg | From | To | Heading |
|---|---|---|---|
| 1 | (56, 8) | (56.305, 34.5605) | held at 90 |
| 2 | (56.305, 34.5605) | (20.8177, 35.3673) | held at 90 (drives sideways, to the left) |
| 3 | (20.8177, 35.3673) | (20.2889, 117.6906) | 90 to 0 |
| 4 | (20.2889, 117.6906) | (9.6135, 117.4992) | held at 0 |

* Passes the INIT checks with the 16 in robot (end gap to the wall 1.6 in). It ends in the loading zone: LEAVE yes, PARK yes (94 sq in in the zone).
* **Warning: flower tower 2** (estimated at (10, 44); tower 4 on blue). Leg 3 runs up x = 20.5, and the robot's body reaches the tower
  (estimate good to +/- 10 in). Look at the real field.
* Leg 2 drives sideways with the heading held, so it relies on the strafe dead wheel being right; the Localization Test already showed that works.

## Trace 3 Shoot

Shoots first, then drives the Trace 3 route (it extends `Trace3`, so it has the same poses, checks and safety stops).

1. START: the shooter spins up to `Shoot.SHOOT_RPM` (1450). The robot stays put.
2. The intake starts when at least `SPIN_UP_MIN_SEC` = 3 s have passed since the shooter started AND the shooter is up to speed (or
   `SPIN_UP_MAX_SEC` = 5 s has passed, whichever is first). It then runs in at `Intake.INTAKE_RPM` (75) for `INTAKE_SEC` = 6 s.
3. Both are switched off.
4. The Trace 3 route runs. The route timeout and start delay count from here.

The shoot settings are in Panels under class `ShootSequence` (shared by every auto that shoots first): raise `SPIN_UP_MIN_SEC` for a longer wait before the intake; set both it and `SPIN_UP_MAX_SEC`
to 0 to start the intake at once. The shoot and intake step takes up to 11 s of the 30 s autonomous. Needs the motors `shoot` and `intake` in the configuration (docs/HARDWARE_CONFIG.md). Both motors are switched off
however the OpMode ends, including STOP. The INIT screen shows a SHOOT PROBLEM / INTAKE PROBLEM line if a motor is misconfigured.

Simulation (stand-in follower and motors): intake ran 6.0 s, both switched off before the first leg, route ends at (9.61, 117.50) on red and
(134.39, 26.50) on blue; STOP at any point switches both motors off.

## Trace 4

Waits 10 s, shoots, then drives a short route. In order:

1. START: wait `Trace4.DELAY_SEC` = 10 s, robot still.
2. The shoot step, exactly as in Trace 3 Shoot (`ShootSequence`: shooter to 1450 RPM, intake 6 s once the shooter is up to speed and at least 3 s
   have passed, both off).
3. The route:

| Leg | From | To | Heading |
|---|---|---|---|
| 1 | (59.5915, **136**) | (59.6372, 117.1729) | -90 to 0 (turns +90) |
| 2 | (59.6372, 117.1729) | (10.6668, 122.3354) | held at 0 (drives to the left) |

* **Start changed from the export.** The export's start y was 132.6591. For the 16 in robot facing -90 (back to the top wall) that is 3.3 in off the
  wall, and the start rules say the robot must start touching the perimeter wall, so the INIT check **refused** it. The start is now y = 136 (the
  robot's back edge on the wall at y = 144), so leg 1 is 3.3 in longer than in the export. Place the robot with its back against the top wall at
  x about 59.6, facing down the field.
* Passes the other INIT checks with the 16 in robot (the end pose is 2.7 in inside the left wall).
* **Warning: flower tower 1** (estimated at (40, 128); tower 3 on blue). Both legs pass it, and the robot's body reaches it (the estimate is good
  to +/- 10 in). Look at the real field.
* **Time:** 10 s + up to 11 s of shoot step = up to 21 s of the 30 s autonomous before the route starts, leaving about 9 s for the route. Lower
  `DELAY_SEC` or `ShootSequence.SPIN_UP_MAX_SEC` if the route does not finish.

Simulation (stand-in follower and motors): shooter started 10.0 s after START, intake 3.0 s later for 6.0 s, both off before the first leg, route ends at
(10.67, 122.34) on red and (133.33, 21.66) on blue; STOP during the wait or the shoot step leaves everything off and undriven.

## Adding another Trace

Copy `Trace1.java` (or `Trace2.java` for straight lines only), rename the class and `@Autonomous(name = ...)`, change `title()` and the poses, and list the legs with
`line(from, to, constantHeading)` and `curve(from, control, to, constantHeading)`. Override `endsInZone()` to return `false` if the route is not
meant to finish in the loading zone (then no LEAVE / PARK lines are shown).

## ROUTEARTIST

Driver Hub autonomous "ROUTEARTIST" (group "Competition"), class `RouteArtist`. Six paths from its Pedro Pathing export, with the dropper and
the intake used between paths. Same INIT checks, live safety stops and red / blue switch as the Traces. Settings in Panels under `RouteArtist`:
`SECTION_WAIT_SEC` (1 s), `INTAKE_SEC` (4 s), `PATH3_ROBOT_LENGTH_IN` (23 in).

| Step | What | Heading |
|---|---|---|
| START | dropper UP (it is not moved at INIT) | |
| path 1 | line (57.9034, 6.3614) -> (57.78, 11.059) | held at 90 |
| | wait 1 s | |
| path 2 | line (57.78, 11.059) -> (22.5579, 46.4895) | 90 to 180 |
| | wait 1 s, **dropper DOWN**, wait 1 s | |
| path 3 | line (22.5579, 46.4895) -> (11.3938, 46.4609), **shortened** (export: (7.8938, 46.4519)) | tangent (faces the way it drives, about 180) |
| | wait 1 s, **intake in 4 s**, intake off, wait 1 s | |
| path 4 | line (11.3938, 46.4609) -> (28.7986, 46.6296) | held at 180 |
| | wait 1 s, **dropper UP**, wait 1 s | |
| path 5 | curve, controls (0, 134.1198) and (65.6263, 86.3767): (28.7986, 46.6296) -> (58.4805, 129.1579) | 180 to -90 (a 90 degree turn) |
| | wait 1 s | |
| path 6 | line (58.4805, 129.1579) -> (11.7638, 121.5956) | -90 to 0 |

* **Path 3 shortened** as if the robot were 23 in long front to back instead of 16 in (only that path): it stops (23 - 16) / 2 = 3.5 in sooner along
  the same line, so a 23 in robot's front would stop where the 16 in robot's front stopped. Path 4 starts from the shortened end.
* **Start kept as exported.** y = 6.3614 puts a 16 in robot's back edge 1.64 in past the wall line. That is inside the 2 in wall margin
  (`LeaveAndPark.WALL_TOLERANCE_IN`), so INIT accepts it, but only about 0.4 in (or a few degrees of heading) of odometry noise at the start is left
  before the live wall check stops the robot. If it stops at the start with "outside the field walls", raise `WALL_TOLERANCE_IN` a little in Panels.
* Every path with steps after it ends with the robot **holding** its end pose while the steps run, and the live checks keep running. The route
  timeout (`LeaveAndPark.TIMEOUT_SEC`, 25 s) counts driving time only. Waits and intake add 12 s, so the driving must take under about 18 s.
* The INIT check passes on red and blue. Flower towers 1 and 2 (estimated positions) are close to the route: warnings only, check on the real field.
* **Adding the shooter later:** put `shootStep()` into the list in `RouteArtist.actionsAfterLeg` after the path you want (an example line is there).
  It creates the `ShootSequence` at INIT (the `shoot` motor must then be in the configuration), runs it with the robot holding still (shooter up to
  speed, intake feeds it, both off; settings in Panels under ShootSequence), and switches it off if the OpMode ends.
* Simulation (stand-in follower, servos and intake): every step in the order above, the intake off at STOP mid-step, blue mirrored, a shoot step
  added after path 6 runs and finishes with both motors off. Not yet run on the robot.

Steps between paths are a `RouteAutoBase` feature (`actionsAfterLeg`, `Step`, `waitStep`); the plain Traces have none and drive exactly as before.
