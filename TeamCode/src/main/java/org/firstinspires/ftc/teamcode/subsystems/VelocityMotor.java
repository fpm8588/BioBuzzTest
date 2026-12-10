package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

/**
 * One motor run at a speed in RPM (the motor controller holds the speed with its own velocity control; the encoder must be plugged in).
 * Shoot and Intake are built on this.
 *
 * The maths is the standard one (the REV and FTC docs, and public goBILDA flywheel code, use it): the SDK works in encoder ticks per second, so
 *     ticks per second = RPM / 60 x ticks per output-shaft revolution          and          RPM = ticks per second x 60 / ticks per revolution.
 * Everything depends on the ticks per revolution, which comes from the first of these that is set:
 *   1. ticksPerRevOverride (Shoot.TICKS_PER_REV / Intake.TICKS_PER_REV): a number you measured, e.g. with the hand-turn check in Test Shoot;
 *   2. gearRatio (Shoot.GEAR_RATIO / Intake.GEAR_RATIO): the ratio printed on a goBILDA Yellow Jacket, looked up in YellowJacket;
 *   3. the motor type chosen in the Driver Hub configuration (it may not match the real motor, see YellowJacket).
 * The measured RPM is worked out with the same number, so it cannot reveal a wrong ticks per revolution: check it with the hand-turn check.
 */
final class VelocityMotor {

    private final DcMotorEx motor;
    private final double ticksPerRev;
    private final double maxTargetRpm;   // 0 = not known
    private final String source;
    private final String setupError;     // null if the ticks per revolution could be worked out
    private double ticksOffset;          // so the raw count can be zeroed in software

    /**
     * @param gearRatio           the Yellow Jacket's printed gear ratio (1, 3.7, 13.7 ...); 0 or less = not given
     * @param ticksPerRevOverride encoder ticks per OUTPUT revolution to use; 0 or less = not given
     * @param floatWhenStopped    true = the motor coasts when stopped (flywheels), false = it brakes
     */
    VelocityMotor(HardwareMap hardwareMap, String name, boolean reversed, double gearRatio, double ticksPerRevOverride, boolean floatWhenStopped) {
        motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(floatWhenStopped ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // velocity control needs the encoder

        YellowJacket spec = gearRatio > 0 ? YellowJacket.forRatio(gearRatio) : null;
        if (ticksPerRevOverride > 0) {
            ticksPerRev = ticksPerRevOverride;
            maxTargetRpm = spec == null ? 0 : spec.maxTargetRpm();
            source = "TICKS_PER_REV setting";
            setupError = null;
        } else if (gearRatio > 0) {
            if (spec == null) {
                ticksPerRev = 0;
                maxTargetRpm = 0;
                source = "none";
                setupError = String.format("gear ratio %.1f:1 is not in the goBILDA table (%s): set GEAR_RATIO to one of those or set TICKS_PER_REV", gearRatio, YellowJacket.knownRatios());
            } else {
                ticksPerRev = spec.ticksPerOutputRev;
                maxTargetRpm = spec.maxTargetRpm();
                source = "goBILDA spec, " + spec.nominalRatio + ":1";
                setupError = null;
            }
        } else {
            MotorConfigurationType type = motor.getMotorType();
            ticksPerRev = type == null ? 0 : type.getTicksPerRev();
            maxTargetRpm = type == null ? 0 : type.getMaxRPM() * type.getAchieveableMaxRPMFraction();
            source = "Driver Hub motor type";
            setupError = null;
        }
    }

    /** null if all is well, else what is wrong (shown on the screen). */
    String problem(double requestedRpm) {
        if (setupError != null) return setupError;
        if (ticksPerRev <= 0) {
            return "no ticks per revolution known: set GEAR_RATIO or TICKS_PER_REV, or choose this motor's type in the Driver Hub configuration";
        }
        if (maxTargetRpm > 0 && Math.abs(requestedRpm) > maxTargetRpm) {
            return String.format("%.0f RPM is more than this motor can reach (about %.0f RPM)", Math.abs(requestedRpm), maxTargetRpm);
        }
        return null;
    }

    /** Run at this speed (negative = the other way). Does nothing, and stops the motor, if the ticks per revolution are not known. */
    void setRpm(double rpm) {
        if (ticksPerRev <= 0) {
            motor.setPower(0);
            return;
        }
        motor.setVelocity(rpm * ticksPerRev / 60.0);
    }

    /** Measured speed in RPM (negative = running the other way). 0 if the ticks per revolution are not known. */
    double getRpm() {
        return ticksPerRev <= 0 ? 0 : motor.getVelocity() * 60.0 / ticksPerRev;
    }

    void stop() {
        motor.setPower(0);
    }

    /** The ticks per output revolution in use. */
    double ticksPerRev() {
        return ticksPerRev;
    }

    /** Where the ticks per revolution came from, with the number, for the screen. */
    String describe() {
        return ticksPerRev <= 0 ? "unknown" : String.format("%.1f ticks/rev (%s)", ticksPerRev, source);
    }

    /** The raw encoder count since zeroTicks() (or since the motor was created). Turn the wheel exactly one revolution by hand to measure the ticks per revolution. */
    double ticks() {
        return motor.getCurrentPosition() - ticksOffset;
    }

    void zeroTicks() {
        ticksOffset = motor.getCurrentPosition();
    }
}
