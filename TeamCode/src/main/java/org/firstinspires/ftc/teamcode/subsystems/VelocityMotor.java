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

    // --- safety cut-off (see update()) ---
    /** The motor is cut if it runs faster than this multiple of the asked speed (plus OVERSPEED_MARGIN_RPM) for OVERSPEED_PERSIST_SEC. */
    static final double OVERSPEED_FACTOR = 1.5;
    static final double OVERSPEED_MARGIN_RPM = 150;
    static final double OVERSPEED_PERSIST_SEC = 0.3;
    /** ... or if, from NO_SPEED_GRACE_SEC after it was asked to run, it turns slower than this fraction of the asked speed (or the wrong way) for NO_SPEED_PERSIST_SEC. */
    static final double NO_SPEED_FRACTION = 0.25;
    static final double NO_SPEED_GRACE_SEC = 0.7;
    static final double NO_SPEED_PERSIST_SEC = 0.3;
    /** Healthy again once it has reached this fraction of the asked speed. */
    static final double HEALTHY_FRACTION = 0.5;

    private double targetRpm;            // 0 = not asked to run
    private double runningSince = -1;    // seconds, when it was asked to run
    private double overSince = -1, lowSince = -1;
    private boolean tripped;             // the cut-off has stopped the motor; cleared by stop()
    private String tripMessage;          // why, shown on the screen until the motor runs healthily again
    private final String label;

    /**
     * @param gearRatio           the Yellow Jacket's printed gear ratio (1, 3.7, 13.7 ...); 0 or less = not given
     * @param ticksPerRevOverride encoder ticks per OUTPUT revolution to use; 0 or less = not given
     * @param floatWhenStopped    true = the motor coasts when stopped (flywheels), false = it brakes
     */
    VelocityMotor(HardwareMap hardwareMap, String name, boolean reversed, double gearRatio, double ticksPerRevOverride, boolean floatWhenStopped) {
        motor = hardwareMap.get(DcMotorEx.class, name);
        label = name;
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
        if (tripMessage != null) return tripMessage;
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
        if (ticksPerRev <= 0 || tripped) {
            motor.setPower(0);   // refuses to run: unknown ticks per revolution, or the cut-off has stopped it (stop() re-arms it)
            return;
        }
        if (rpm != targetRpm || runningSince < 0) {
            runningSince = now();
            overSince = -1;
            lowSince = -1;
        }
        targetRpm = rpm;
        motor.setVelocity(rpm * ticksPerRev / 60.0);
    }

    private static double now() {
        return System.nanoTime() / 1e9;
    }

    /**
     * Safety cut-off. CALL THIS EVERY LOOP while the motor may be running (it only looks at the clock and the measured speed; it sends nothing
     * to the hub while all is well). It switches the motor off, and says why on the screen, if:
     *   - the wheel turns far faster than asked: the speed feedback or the ticks per revolution is wrong, and the motor would run away; or
     *   - the wheel is not turning at the asked speed (or is turning the wrong way) a moment after it was asked to run: usually the ENCODER
     *     is not being read (cable not plugged into this motor's port), so the controller pushes harder and harder, or the wheel is jammed.
     * After a cut-off the motor stays off until stop() is called (release the trigger), then it can be tried again.
     */
    void update() {
        if (tripped || targetRpm == 0 || ticksPerRev <= 0 || runningSince < 0) return;
        double t = now();
        double asked = Math.abs(targetRpm);
        double along = getRpm() * Math.signum(targetRpm);   // measured speed in the asked direction

        if (along > OVERSPEED_FACTOR * asked + OVERSPEED_MARGIN_RPM) {
            if (overSince < 0) overSince = t;
            if (t - overSince >= OVERSPEED_PERSIST_SEC) {
                trip(String.format("%s: turning %.0f RPM but only %.0f was asked for. Stopped. The encoder count or the ticks per revolution (GEAR_RATIO) is wrong, or the encoder is loose or reversed.", label, along, asked));
                return;
            }
        } else {
            overSince = -1;
        }

        if (t - runningSince >= NO_SPEED_GRACE_SEC) {
            if (along < NO_SPEED_FRACTION * asked) {
                if (lowSince < 0) lowSince = t;
                if (t - lowSince >= NO_SPEED_PERSIST_SEC) {
                    trip(String.format("%s: reads %.0f RPM, %.0f asked for, %.1f s after starting. Stopped. Most likely the ENCODER CABLE is not plugged into this motor's port (so the controller keeps pushing harder); otherwise the wheel is jammed or REVERSED is wrong.", label, along, asked, t - runningSince));
                }
            } else {
                lowSince = -1;
            }
        }

        if (tripMessage != null && along >= HEALTHY_FRACTION * asked) tripMessage = null;   // it ran properly: forget the old warning
    }

    private void trip(String message) {
        tripped = true;
        tripMessage = message;
        motor.setPower(0);
    }

    /** true while the safety cut-off has the motor stopped (until stop() is called). */
    boolean isTripped() {
        return tripped;
    }

    /** Measured speed in RPM (negative = running the other way). 0 if the ticks per revolution are not known. */
    double getRpm() {
        return ticksPerRev <= 0 ? 0 : motor.getVelocity() * 60.0 / ticksPerRev;
    }

    void stop() {
        motor.setPower(0);
        targetRpm = 0;
        runningSince = -1;
        overSince = -1;
        lowSince = -1;
        tripped = false;   // re-armed: the next setRpm() may run (tripMessage stays until it runs healthily)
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
