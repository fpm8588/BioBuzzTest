package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * Bench test and fine-tuning for the Dropper (servo1 + servo2), gamepad1:
 *   right bumper -> toggle DOWN / UP, exactly as in Competition TeleOp
 *   a -> down() (both servos to their DOWN set points)      b -> up() (both to their UP set points)
 *
 * FINE-TUNING the set points (nothing moves until the first button press):
 *   left bumper   -> choose which servo the D-pad moves: servo1, servo2, or BOTH
 *   D-pad up/down -> move it by STEP (0.01)        D-pad right/left -> move it by BIG_STEP (0.05)
 *   y -> save where the chosen servo(s) are now as their DOWN set point
 *   x -> save where the chosen servo(s) are now as their UP set point
 * Saving changes Dropper.SERVO1_DOWN etc. only until the robot restarts: copy the numbers shown on the screen into Dropper.java
 * (or set them in Panels). Move in small steps near the ends: a servo pushed against a hard stop buzzes, gets hot and can burn out.
 */
@Configurable
@TeleOp(name = "Test Dropper", group = "subsystems")
public class TestDropper extends OpMode {

    /** D-pad up/down step and D-pad left/right step (positions go from 0.0 to 1.0). */
    public static double STEP = 0.01;
    public static double BIG_STEP = 0.05;

    private Dropper dropper;
    private int selected = 2;            // 0 = servo1, 1 = servo2, 2 = both
    private double pos1, pos2;           // what the D-pad is moving
    private boolean moved = false;

    @Override
    public void init() {
        dropper = new Dropper(hardwareMap);
        pos1 = Dropper.SERVO1_UP;
        pos2 = Dropper.SERVO2_UP;
        telemetry.addLine("Nothing moves until you press a button.");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.rightBumperWasPressed()) { dropper.toggle(); syncFromSetPoints(); }
        if (gamepad1.aWasPressed()) { dropper.down(); syncFromSetPoints(); }
        if (gamepad1.bWasPressed()) { dropper.up(); syncFromSetPoints(); }
        if (gamepad1.leftBumperWasPressed()) selected = (selected + 1) % 3;

        double nudge = 0;
        if (gamepad1.dpadUpWasPressed()) nudge += STEP;
        if (gamepad1.dpadDownWasPressed()) nudge -= STEP;
        if (gamepad1.dpadRightWasPressed()) nudge += BIG_STEP;
        if (gamepad1.dpadLeftWasPressed()) nudge -= BIG_STEP;
        if (nudge != 0) {
            if (selected != 1) pos1 = clamp(pos1 + nudge);
            if (selected != 0) pos2 = clamp(pos2 + nudge);
            dropper.setPositions(pos1, pos2);
            moved = true;
        }

        if (gamepad1.yWasPressed()) {
            if (selected != 1) Dropper.SERVO1_DOWN = pos1;
            if (selected != 0) Dropper.SERVO2_DOWN = pos2;
        }
        if (gamepad1.xWasPressed()) {
            if (selected != 1) Dropper.SERVO1_UP = pos1;
            if (selected != 0) Dropper.SERVO2_UP = pos2;
        }

        telemetry.addData("state", moved ? "fine-tuning (D-pad)" : dropper.describe());
        telemetry.addData("D-pad moves (left bumper changes)", selected == 0 ? "servo1" : selected == 1 ? "servo2" : "BOTH");
        telemetry.addData("servo1 position now", fmt(dropper.position1()));
        telemetry.addData("servo2 position now", fmt(dropper.position2()));
        telemetry.addData("servo1 set points", "UP %.3f   DOWN %.3f", Dropper.SERVO1_UP, Dropper.SERVO1_DOWN);
        telemetry.addData("servo2 set points", "UP %.3f   DOWN %.3f", Dropper.SERVO2_UP, Dropper.SERVO2_DOWN);
        telemetry.addLine("Copy the set points into Dropper.java when you are happy with them (saving here is lost at restart).");
        telemetry.update();
    }

    /** After toggle/up/down the D-pad carries on from where the servos now are. */
    private void syncFromSetPoints() {
        pos1 = dropper.isDown() ? Dropper.SERVO1_DOWN : Dropper.SERVO1_UP;
        pos2 = dropper.isDown() ? Dropper.SERVO2_DOWN : Dropper.SERVO2_UP;
        moved = false;
    }

    private static double clamp(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "not moved yet" : String.format("%.3f", v);
    }
}
