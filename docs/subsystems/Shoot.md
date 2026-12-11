# Shoot

The shooter: one flywheel motor held at 600 RPM. It runs on velocity (the motor controller holds the speed), not on power, so it stays near
600 as the battery drains and when a game piece loads it.

- **Package:** `org.firstinspires.ftc.teamcode.subsystems`
- **Source:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Shoot.java` (uses `VelocityMotor.java`, shared with the Intake)
- **Bench test:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/TestShoot.java` (Driver Hub: "Test Shoot": a = spin, b or back = stop)
- **In the match:** Competition TeleOp, hold the driver's (controller 1) right trigger (`CompTeleOpControls.shoot`)

## Hardware

| Field | Type | Config name |
| --- | --- | --- |
| motor | DcMotorEx (FORWARD, RUN_USING_ENCODER, coasts when stopped) | `shoot` |

> The config name must match the Driver Hub configuration exactly, the encoder must be plugged in, and the motor type must be set
> (it gives the ticks per revolution; see docs/HARDWARE_CONFIG.md).

## Functions

- `spin()` - run at `SHOOT_RPM`
- `stop()` - cut power (the wheel coasts down)
- `getRpm()` - measured speed, RPM
- `isAtSpeed()` - true while spinning and within `AT_SPEED_TOLERANCE_RPM` of the target (the TeleOp screen shows READY)
- `problem()` - null, or what is wrong with the motor set-up (shown on the screen)

## Tuning (Panels)

- `SHOOT_RPM` = 600 (10% of the 1:1 motor's 6000 RPM free speed; starts slow on purpose, raise it in steps)
- `AT_SPEED_TOLERANCE_RPM` = 100
- `GEAR_RATIO` = 1 (the shooter is a 1:1) - the gear ratio printed on the goBILDA Yellow Jacket (1, 3.7, 5.2, 13.7, 19.2, 26.9, 50.9, 99.5 or 139). When set, the encoder counts per
  revolution and the top speed come from goBILDA's spec (`YellowJacket.java`) and the Driver Hub motor type is ignored. **Set this if the shooter runs at the wrong speed.**
- `TICKS_PER_REV` = 0 - ticks per output revolution you measured (see below); wins over `GEAR_RATIO`. 0 = not given.
- `SET_VELOCITY_PIDF` = true - used only when `ENCODER_REVERSED` is false (the hub's own speed control): when `GEAR_RATIO` names the motor, the code gives the hub's velocity controller gains worked out from that motor's spec (F = 32767 / top
  speed in ticks per second = 11.70 for a 1:1, P = 0.1 F, I = 0.1 P, D = 0: the standard starting values of the FTC community's "Motor PIDF Tuning Guide"). Without it the
  hub uses gains it derived from the **Driver Hub motor type**; if that type's top speed is wrong, the feedforward F is wrong and the controller can sit at full power
  whatever the target is. Test Shoot shows the "velocity PIDF" the hub has now. false = leave the hub's own gains.
- `ENCODER_REVERSED` = true - **this shooter's encoder counts the opposite way to the way the motor drives** (found on the robot: the encoder read the wheel going the wrong way while it
  moved the right way). The hub's own speed control then sees the wheel slowing as it speeds up and runs the motor away at full power, and `REVERSED` cannot fix it (it flips the drive and the
  encoder together). With this on, the code holds the speed itself: every loop it reads the speed, turns the sign round, and sets the power to feedforward + P x error + I x integral
  (feedforward = the asked ticks/s / the motor's top ticks/s = 2800 for the 1:1), with the power capped at 1.5 x what the speed needs + 0.15 so a failed sensor cannot run the wheel
  away. Needs `GEAR_RATIO`. Read at INIT; the motor runs in RUN_WITHOUT_ENCODER (the encoder still counts).
- `SPEED_KP_RATIO` = 1.0, `SPEED_KI_RATIO` = 1.0 - the software controller's gains as multiples of the feedforward gain, live-editable in Panels. Raise P for a stiffer hold, lower both if the
  speed hunts. (Simulated: settles in about 0.4 s, about 5 % overshoot, back within 5 % of the target about 3 s after a 20 % load.)
- `REVERSED` = false. All are read when the Shoot is created, i.e. at INIT.

Order used for the ticks per revolution: `TICKS_PER_REV`, then `GEAR_RATIO`, then the motor type in the Driver Hub configuration. The shooter now has `GEAR_RATIO` = 1, so it no longer depends on the Hub's motor type; the intake still does until its ratio is set.

## Safety cut-off (stops a runaway shooter)

`Shoot.update()` is called every loop (TeleOp, Test Shoot, the shoot step of Trace 3 Shoot and Trace 4). It switches the motor OFF, and shows a SHOOT PROBLEM
line saying why, if:

- the wheel turns far faster than asked (more than 1.5 x the target + 150 RPM for 0.3 s): the speed feedback or the ticks per revolution is wrong;
- or, from 0.7 s after it was asked to run, it reads under 25 % of the asked speed (or negative) for 0.3 s: **usually the encoder cable is not plugged
  into the shoot motor's port**, so the controller never sees any speed and pushes harder and harder to full power; or the wheel is jammed; or `REVERSED` is wrong.

After a cut-off the motor stays off until the trigger is released (`stop()`), the warning stays on the screen until it has run properly again, and in
the autos the shoot step is skipped and the route goes on. While all is well it sends nothing to the hub. The Intake has the same cut-off.

## Notes

- **The measured RPM on the screen is NOT a check of the ticks per revolution.** It is worked out with the same number as the speed command, so if that number
  is wrong the wheel really spins wrong (too fast if the number is too big) while the screen looks plausible or just reads low. The Test Shoot screen shows
  "ticks/rev in use" and where it came from; the INIT screens of the shoot autos and the TeleOp screen show it too.
- **Hand-turn check (once, motor stopped):** Test Shoot, press X (zeroes the raw count), turn the flywheel by hand exactly ONE full turn, read "raw encoder ticks".
  That is the true ticks per revolution. A goBILDA 1:1 reads about 28, 3.7:1 about 104, 13.7:1 about 384. If it does not match "ticks/rev in use", set
  `Shoot.GEAR_RATIO` to the ratio on the motor (or put the number you measured in `Shoot.TICKS_PER_REV`) and INIT again.
- The RPM is the speed of the motor's OUTPUT shaft. If a belt or gears sit between the motor and the flywheel, the wheel turns at a different speed.
- The conversion is the standard one (REV and FTC docs, public goBILDA flywheel code): ticks per second = RPM / 60 x ticks per output revolution.
- Replaces the old two-wheel `Shooter` (`shoot1`, `shoot2`, ticks per second presets) and the shot-angle Adjustor, which are gone.
