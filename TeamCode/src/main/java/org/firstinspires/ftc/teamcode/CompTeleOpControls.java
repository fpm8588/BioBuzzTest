// @ftc-toolchain generated: controls — scaffolded; driver edits expected
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Controller bindings for CompTeleOp. EDIT THIS FILE to remap controls —
 * change only which gamepad button/stick each action uses. No robot logic here.
 * driver = gamepad1, operator = gamepad2.
 */
public class CompTeleOpControls {

    // ===== DRIVE =====
    // Pedro's own teleop mapping: forward is negative on the stick; Pedro's strafe is positive to the LEFT but the stick is positive to
    // the RIGHT; and a positive turn is counter-clockwise (left) but the stick is positive to the right. So all three are negated.
    // (The motor directions in Constants.java are set so that the robot then drives the way the stick points.)
    /**
     * Drive mode. true (as shipped) = FIELD-centric: forward on the stick is always the same way on the field, however the robot is turned.
     * The follower's heading is zero at the facing the robot has at INIT, and that facing is "forward": at INIT point the robot AWAY from
     * you (down the field), or press the driver's A + B together while it faces that way, which re-zeroes the heading to the current
     * facing (do that any time the heading drifts). false = ROBOT-centric: forward on the stick is where the robot's front points.
     */
    public static boolean FIELD_CENTRIC = true;

    /** Sticks closer to centre than this count as zero (a worn stick that does not rest at exactly 0 would creep the robot). Rescaled so full stick is still 1. */
    public static double STICK_DEADZONE = 0.08;

    private static double deadzone(double v) {
        double a = Math.abs(v);
        if (a < STICK_DEADZONE) return 0;
        return Math.signum(v) * (a - STICK_DEADZONE) / (1.0 - STICK_DEADZONE);
    }

    public static double driveForward(Gamepad driver, Gamepad operator) { return -deadzone(driver.left_stick_y); }
    public static double driveStrafe(Gamepad driver, Gamepad operator) { return -deadzone(driver.left_stick_x); }

    /** How much of the stick the turn uses: 1.0 = full, lower = gentler (it is 0.6; it was 0.8, and 1.0 before that). Slow mode still multiplies this by 0.4. */
    public static double TURN_SENSITIVITY = 0.6;
    public static double driveTurn(Gamepad driver, Gamepad operator) { return -deadzone(driver.right_stick_x) * TURN_SENSITIVITY; }

    // ===== SLOW MODE =====
    // Driver's left BUMPER (it was the left trigger; that is the intake now).
    public static boolean slowMode(Gamepad driver, Gamepad operator) { return driver.left_bumper; }

    // ===== ACTIONS =====
    // Shoot: hold the DRIVER's right trigger to spin the flywheel at 1450 RPM, release to stop
    public static boolean shoot(Gamepad driver, Gamepad operator) { return driver.right_trigger > 0.1; }
    // Intake in (75 RPM): hold the DRIVER's left trigger
    public static boolean intakeIn(Gamepad driver, Gamepad operator) { return driver.left_trigger > 0.1; }
    // Intake out / reject (75 RPM the other way): hold
    public static boolean intakeOut(Gamepad driver, Gamepad operator) { return driver.dpad_left; }

    // Dropper (servo1 + servo2): each PRESS of the DRIVER's right bumper toggles it, down then up (CompTeleOp acts on the press, not the hold)
    public static boolean dropperToggle(Gamepad driver, Gamepad operator) { return driver.right_bumper; }

    // ===== AUTOMATION TRIGGERS =====
    // Zero the robot's heading in the Pedro follower to the driver's current facing, for when the IMU heading drifts mid-match.
    public static boolean resetHeading(Gamepad driver, Gamepad operator) { return driver.a && driver.b; }
}
