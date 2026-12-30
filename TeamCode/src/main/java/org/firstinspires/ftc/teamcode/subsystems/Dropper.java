package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The dropper: two servos, "servo1" and "servo2", that move together between two set points, UP and DOWN.
 * Each servo has its own UP and DOWN position, so two servos mounted as mirror images (one has to turn the other way) are handled by giving
 * them different numbers. The set points were found with the "Test Dropper" OpMode.
 *
 * Works the same from any OpMode, autonomous or teleop: create it with the hardware map (a missing servo then fails right there, at INIT),
 * then call up() / down() / toggle(). Creating it does NOT move the servos; nothing moves until one of those is called.
 * Servos give no feedback, so isMoving() is only a timer (MOVE_SEC after the last command): an auto can wait on it before driving off.
 */
@Configurable
public class Dropper {

    // Hardware configuration names (must match the Driver Hub configuration, case-sensitive)
    public static final String SERVO1_NAME = "servo1";
    public static final String SERVO2_NAME = "servo2";

    // --- Set points, 0.0 to 1.0 (found by the team with Test Dropper). Live-editable in Panels; used at the next up()/down(). ---
    // servo2 is mounted as a mirror image of servo1, so it moves the other way (its DOWN is below its UP).
    public static double SERVO1_UP = 0.4;
    public static double SERVO1_DOWN = 0.9;
    public static double SERVO2_UP = 0.6;
    public static double SERVO2_DOWN = 0.1;

    /** Roughly how long the servos take to get from one set point to the other, seconds. Only used by isMoving(). Measure it and set it. */
    public static double MOVE_SEC = 0.5;

    private final Servo servo1, servo2;
    private final ElapsedTime sinceCommand = new ElapsedTime();
    private boolean down = false;
    private boolean commanded = false; // false until the first up()/down(): the servos are not being driven yet

    public Dropper(HardwareMap hardwareMap) {
        servo1 = hardwareMap.get(Servo.class, SERVO1_NAME);
        servo2 = hardwareMap.get(Servo.class, SERVO2_NAME);
    }

    /** Move both servos to their UP set points. */
    public void up() {
        setBoth(SERVO1_UP, SERVO2_UP);
        down = false;
    }

    /** Move both servos to their DOWN set points ("drop"). */
    public void down() {
        setBoth(SERVO1_DOWN, SERVO2_DOWN);
        down = true;
    }

    /** DOWN if it is up (or has not been moved yet), UP if it is down. One call per button press. */
    public void toggle() {
        if (down) up(); else down();
    }

    /** true after down(), false after up() (and before either). */
    public boolean isDown() {
        return down;
    }

    /** true for MOVE_SEC after the last up()/down(): the servos are probably still travelling. */
    public boolean isMoving() {
        return commanded && sinceCommand.seconds() < MOVE_SEC;
    }

    /** Send any position to each servo (clamped to 0..1), for fine-tuning. up()/down()/toggle() still use the set points. */
    public void setPositions(double pos1, double pos2) {
        setBoth(pos1, pos2);
    }

    /** The position last sent to servo1 / servo2 (NaN before the first command). A servo cannot report where it really is. */
    public double position1() {
        return commanded ? servo1.getPosition() : Double.NaN;
    }

    public double position2() {
        return commanded ? servo2.getPosition() : Double.NaN;
    }

    /** "UP", "DOWN" or "not moved yet", for the screen. */
    public String describe() {
        return !commanded ? "not moved yet" : down ? "DOWN" : "UP";
    }

    private void setBoth(double pos1, double pos2) {
        servo1.setPosition(clamp(pos1));
        servo2.setPosition(clamp(pos2));
        sinceCommand.reset();
        commanded = true;
    }

    private static double clamp(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }
}
