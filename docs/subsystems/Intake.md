# Intake

The intake: one motor held at 900 RPM, in or out. It runs on velocity (the motor controller holds the speed), not on power.

- **Package:** `org.firstinspires.ftc.teamcode.subsystems`
- **Source:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Intake.java` (uses `VelocityMotor.java`, shared with the Shoot)
- **Bench test:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/TestIntake.java` (Driver Hub: "Test Intake": a = in, b = out, back = stop)
- **In the match:** Competition TeleOp, hold the driver's (controller 1) left trigger (in) or D-pad left (out / reject) (`CompTeleOpControls`)

## Hardware

| Field | Type | Config name |
| --- | --- | --- |
| motor | DcMotorEx (FORWARD, RUN_USING_ENCODER, brakes when stopped) | `intake` |

> The config name must match the Driver Hub configuration exactly, the encoder must be plugged in, and the motor type must be set
> (it gives the ticks per revolution; see docs/HARDWARE_CONFIG.md).

## Functions

- `intakeIn()` - run inward at `INTAKE_RPM`
- `intakeOut()` - run outward at `INTAKE_RPM`
- `stop()` - cut power
- `getRpm()` - measured speed, RPM (negative = outward)
- `problem()` - null, or what is wrong with the motor set-up (shown on the screen)

## Tuning (Panels)

- `INTAKE_RPM` = 900
- `GEAR_RATIO` = 0 - the gear ratio printed on the goBILDA Yellow Jacket (1, 3.7, 5.2, 13.7, 19.2, 26.9, 50.9, 99.5 or 139): ticks per revolution and top speed then come
  from goBILDA's spec instead of the Driver Hub motor type.
- `TICKS_PER_REV` = 0 - ticks per output revolution you measured (Test Intake: X, turn the shaft one full turn by hand, read the raw ticks); wins over `GEAR_RATIO`.
- `SET_VELOCITY_PIDF` = true - used only when `GEAR_RATIO` is set: gives the hub's velocity controller gains from the motor's spec (see `docs/subsystems/Shoot.md`).
- `ENCODER_REVERSED` = false, `SPEED_KP_RATIO` = 1.0, `SPEED_KI_RATIO` = 1.0 - same as the Shoot's (see `docs/subsystems/Shoot.md`): set `ENCODER_REVERSED` to true, with `GEAR_RATIO`, if the cut-off says this motor's encoder counts the wrong way.
- `REVERSED` = false. All read when the Intake is created, i.e. at INIT. Same hand-turn check and caveats as `docs/subsystems/Shoot.md`.

## Safety cut-off

Same as the Shoot's (see `docs/subsystems/Shoot.md`): `Intake.update()` is called every loop and switches the motor off, with an INTAKE PROBLEM line saying why, if it
runs far faster than asked or is not turning at the asked speed (encoder not read, jam, wrong `REVERSED`). It re-arms when the button is released.

## Notes

- 900 RPM at the motor shaft needs a motor that can reach it. A motor with a gearbox rated around 435 RPM or less cannot (the screen warns).
  Check the measured RPM on the screen.
- Replaces the old power-controlled intake (0.6 power).
