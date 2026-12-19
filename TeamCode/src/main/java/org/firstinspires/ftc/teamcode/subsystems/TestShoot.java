package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * Bench test for the Shoot subsystem (gamepad1):
 *   a -> spin() to Shoot.SHOOT_RPM
 *   b or back -> stop()
 *   x -> zero the raw encoder count (for the ticks-per-revolution check below)
 * Shows the measured RPM, so you can check it reaches 1560 (change Shoot.SHOOT_RPM in Panels to test other speeds).
 *
 * CHECK THE TICKS PER REVOLUTION (do this once, with the motor stopped): the measured RPM is worked out with the same ticks-per-rev number as the
 * speed command, so it can read right while the wheel really spins wrong if that number is wrong. To check it: press X (zeroes the raw count), turn
 * the flywheel by hand exactly ONE full turn (mark it), and read "raw encoder ticks". That is the true ticks per revolution; it must match "ticks/rev
 * in use" (a goBILDA 1:1 reads about 28, 3.7:1 about 104, 13.7:1 about 384). If it does not, set Shoot.GEAR_RATIO to the ratio on the motor, or put the
 * number you measured into Shoot.TICKS_PER_REV, and run INIT again (both are read at INIT).
 */
@TeleOp(name = "Test Shoot", group = "subsystems")
public class TestShoot extends OpMode {

    private Shoot shoot;

    @Override
    public void init() {
        shoot = new Shoot(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) shoot.spin();
        if (gamepad1.bWasPressed() || gamepad1.backWasPressed()) shoot.stop();
        if (gamepad1.xWasPressed()) shoot.zeroTicks();

        shoot.update();
        String problem = shoot.problem();
        if (problem != null) telemetry.addData("PROBLEM", problem);
        telemetry.addData("ticks/rev in use", shoot.describe());
        telemetry.addData("velocity PIDF", shoot.describePidf());
        telemetry.addData("raw encoder ticks (X zeroes; turn the wheel 1 turn)", "%.0f", shoot.ticks());
        telemetry.addData("target RPM", "%.0f", Shoot.SHOOT_RPM);
        telemetry.addData("measured RPM", "%.0f", shoot.getRpm());
        telemetry.addData("up to speed", shoot.isAtSpeed());
        telemetry.update();
    }

    @Override
    public void stop() {
        shoot.stop();
    }
}
