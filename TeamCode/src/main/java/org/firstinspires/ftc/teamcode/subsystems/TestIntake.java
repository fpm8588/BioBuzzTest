package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * Bench test for the Intake subsystem (gamepad1):
 *   a -> intakeIn() at Intake.INTAKE_RPM
 *   b -> intakeOut()
 *   back -> stop()
 *   x -> zero the raw encoder count (for the ticks-per-revolution check below)
 * Shows the measured RPM, so you can check it reaches 900 (change Intake.INTAKE_RPM in Panels to test other speeds).
 *
 * CHECK THE TICKS PER REVOLUTION (once, with the motor stopped): press X, turn the intake roller/shaft by hand exactly ONE full turn, and read "raw
 * encoder ticks": that is the true ticks per revolution and must match "ticks/rev in use" (see Test Shoot). If not, set Intake.GEAR_RATIO or
 * Intake.TICKS_PER_REV and run INIT again.
 */
@TeleOp(name = "Test Intake", group = "subsystems")
public class TestIntake extends OpMode {

    private Intake intake;

    @Override
    public void init() {
        intake = new Intake(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) intake.intakeIn();
        if (gamepad1.bWasPressed()) intake.intakeOut();
        if (gamepad1.backWasPressed()) intake.stop();
        if (gamepad1.xWasPressed()) intake.zeroTicks();

        intake.update();
        String problem = intake.problem();
        if (problem != null) telemetry.addData("PROBLEM", problem);
        telemetry.addData("ticks/rev in use", intake.describe());
        telemetry.addData("velocity PIDF", intake.describePidf());
        telemetry.addData("raw encoder ticks (X zeroes; turn the shaft 1 turn)", "%.0f", intake.ticks());
        telemetry.addData("target RPM", "%.0f", Intake.INTAKE_RPM);
        telemetry.addData("measured RPM", "%.0f", intake.getRpm());
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
    }
}
