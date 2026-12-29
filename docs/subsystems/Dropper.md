# Dropper

Two servos, `servo1` and `servo2`, that move together between two set points: UP and DOWN. The set points are placeholders (UP 0, DOWN 1)
until they are tuned with Test Dropper.

- **Package:** `org.firstinspires.ftc.teamcode.subsystems`
- **Source:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Dropper.java`
- **Bench test / fine-tuning:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/TestDropper.java` (Driver Hub: "Test Dropper")
- **In the match:** Competition TeleOp, the driver's (controller 1) **right bumper**: one press drops it, the next brings it up
  (`CompTeleOpControls.dropperToggle`). It is sent UP when TeleOp starts, so the first press always drops it.

## Hardware

| Field | Type | Config name |
| --- | --- | --- |
| servo1 | Servo (standard, not continuous rotation) | `servo1` |
| servo2 | Servo (standard, not continuous rotation) | `servo2` |

> Names must match the Driver Hub configuration exactly. A missing servo stops the OpMode at INIT with a "unable to find a hardware device" error.

## Functions

- `up()` / `down()` - both servos to their UP / DOWN set points
- `toggle()` - DOWN if up (or not moved yet), UP if down
- `isDown()` - true after `down()`
- `isMoving()` - true for `MOVE_SEC` after the last command (a timer: servos give no position feedback)
- `setPositions(p1, p2)` - any positions, for fine-tuning
- `describe()` - "UP", "DOWN" or "not moved yet", for the screen

Creating a `Dropper` does not move anything: the servos are not driven until the first `up()`, `down()` or `toggle()`.

## Tuning (Panels, class Dropper)

- `SERVO1_UP` = 0.0, `SERVO1_DOWN` = 1.0, `SERVO2_UP` = 0.0, `SERVO2_DOWN` = 1.0 - placeholders. Each servo has its own pair, so two mirrored servos
  (one turns the other way) just get different numbers.
- `MOVE_SEC` = 0.5 - how long a move takes; only used by `isMoving()`.

### Finding the set points with Test Dropper (gamepad1)

1. Nothing moves until a button is pressed. Start with the mechanism clear of anything it could hit.
2. **Left bumper** chooses what the D-pad moves: servo1, servo2 or BOTH.
3. **D-pad up/down** moves it by 0.01, **D-pad right/left** by 0.05. Use small steps near the ends: a servo pushed against a hard stop buzzes,
   heats up and can burn out.
4. At the dropped position press **Y** (saves it as DOWN); at the raised position press **X** (saves it as UP).
5. **Right bumper** toggles, **A** = down, **B** = up, to try the saved set points.
6. Saving only lasts until the robot restarts: copy the four numbers on the screen into `Dropper.java`.

## Using it in an autonomous

Create it at INIT, move it when needed, and wait on `isMoving()` if the robot must not drive off before the servos arrive. In a Trace route
(`RouteAutoBase`) use the hooks, for example:

```java
private Dropper dropper;

@Override protected void onInit() { dropper = new Dropper(hardwareMap); dropper.up(); } // UP at INIT = the starting configuration
@Override protected void beforeRoute() {
    dropper.down();
    while (opModeIsActive() && dropper.isMoving()) sleep(10);
}
```

No autonomous uses the dropper yet.
