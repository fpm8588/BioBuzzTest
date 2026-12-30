package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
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
 *
 * Two ways to hold the speed:
 *   - the hub's own velocity controller (default): setVelocity(ticks per second); the hub does the control;
 *   - SOFTWARE speed control, used when encoderReversed is true: the encoder of this motor counts the opposite way to the way the motor drives
 *     (found with a SHOOT PROBLEM "wrong way" cut-off), so the hub's controller would see the wheel slowing as it speeds up and run away at full power,
 *     and Reversing the motor direction cannot fix it (it flips the drive and the encoder together). Then the code holds the speed itself: every update()
 *     it reads the speed, turns the sign round, and sets the power to  feedforward + P x error + I x integral  (the standard flywheel controller), where the
 *     power for the asked speed is ticks per second / the motor's top ticks per second. The power is capped near what the speed needs, so a failed
 *     sensor cannot run the wheel away.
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
    private final String pidfNote;       // what the constructor did to the hub's velocity PIDF

    // --- software speed control (only when encoderReversed) ---
    private final boolean softwareControl;
    private final double encSign;        // -1 when the encoder counts the opposite way to the drive
    private final double maxTps;         // the motor's top speed in ticks per second (0 = not known)
    /** P and I gains as multiples of the feedforward gain (1 / maxTps): see update(). Set by Shoot / Intake from their Panels settings. */
    private double kPRatio = 1.0, kIRatio = 1.0;
    static final double SPEED_FILTER_SEC = 0.08;   // low-pass on the measured speed
    static final double POWER_CAP_FACTOR = 1.5;    // the power is never more than 1.5 x the power the asked speed needs ...
    static final double POWER_CAP_MARGIN = 0.15;   // ... plus this
    static final double INTEGRAL_POWER_LIMIT = 0.25;
    private double filteredTps, integral, lastControlSec = -1, lastPower;

    /**
     * @param gearRatio           the Yellow Jacket's printed gear ratio (1, 3.7, 13.7 ...); 0 or less = not given
     * @param ticksPerRevOverride encoder ticks per OUTPUT revolution to use; 0 or less = not given
     * @param floatWhenStopped    true = the motor coasts when stopped (flywheels), false = it brakes
     * @param setVelocityPidf     true = when the motor's spec is known (gearRatio), give the hub's velocity controller gains worked out from that spec
     *                            instead of the ones it derived from the Driver Hub motor type (see the constructor)
     * @param encoderReversed     true = this motor's encoder counts the opposite way to the way it drives: hold the speed in software with the sign turned round
     */
    VelocityMotor(HardwareMap hardwareMap, String name, boolean reversed, double gearRatio, double ticksPerRevOverride, boolean floatWhenStopped, boolean setVelocityPidf, boolean encoderReversed) {
        motor = hardwareMap.get(DcMotorEx.class, name);
        label = name;
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(floatWhenStopped ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
        softwareControl = encoderReversed;
        encSign = encoderReversed ? -1 : 1;
        // The hub's velocity control needs RUN_USING_ENCODER. Software control sets the power itself, so the hub must not also control it; the encoder
        // still counts (and getVelocity still works) in RUN_WITHOUT_ENCODER.
        motor.setMode(encoderReversed ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : DcMotor.RunMode.RUN_USING_ENCODER);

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

        // The hub's own velocity controller holds the speed. Its gains (feedforward F above all) are worked out from the motor type chosen in the Driver
        // Hub configuration; if that type's top speed is wrong, F is wrong and the controller can saturate at full power whatever the target is.
        // With the real motor known, set the gains from its spec with the standard starting formula (F = 32767 / top speed in ticks per second,
        // P = 0.1 F, I = 0.1 P, D = 0), the same as the "Motor PIDF Tuning Guide" the FTC community uses.
        double topTps = 0;
        if (spec != null) {
            topTps = spec.freeSpeedRpm * spec.ticksPerOutputRev / 60.0;
        } else {
            MotorConfigurationType t2 = motor.getMotorType();
            if (t2 != null) topTps = t2.getMaxRPM() * t2.getTicksPerRev() / 60.0;
        }
        maxTps = topTps;

        if (encoderReversed) {
            pidfNote = maxTps > 0
                    ? String.format("SOFTWARE speed control (encoder reversed): the code holds the speed, feedforward 1/%.0f ticks/s", maxTps)
                    : "SOFTWARE speed control wanted (ENCODER_REVERSED) but the motor's top speed is not known: set GEAR_RATIO";
        } else if (setVelocityPidf && spec != null) {
            double maxTicksPerSec = spec.freeSpeedRpm * spec.ticksPerOutputRev / 60.0;
            double f = 32767.0 / maxTicksPerSec;
            double p = 0.1 * f;
            double i = 0.1 * p;
            motor.setVelocityPIDFCoefficients(p, i, 0, f);
            pidfNote = String.format("set by the code from the spec: P %.2f I %.3f D 0 F %.2f (top speed %.0f ticks/s)", p, i, f, maxTicksPerSec);
        } else {
            pidfNote = "not changed by the code (the hub's own, from the Driver Hub motor type)";
        }
    }

    /** The hub's velocity PIDF now, and whether the code set it, for the screen. F should be about 32767 / 2800 = 11.7 for a goBILDA motor. */
    String describePidf() {
        if (softwareControl) return String.format("%s; P %.2f x kF, I %.2f x kF, power now %.2f", pidfNote, kPRatio, kIRatio, lastPower);
        try {
            PIDFCoefficients c = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            return String.format("hub now P %.2f I %.3f D %.2f F %.2f; %s", c.p, c.i, c.d, c.f, pidfNote);
        } catch (RuntimeException e) {
            return "unreadable; " + pidfNote;
        }
    }

    /** null if all is well, else what is wrong (shown on the screen). */
    String problem(double requestedRpm) {
        if (tripMessage != null) return tripMessage;
        if (setupError != null) return setupError;
        if (ticksPerRev <= 0) {
            return "no ticks per revolution known: set GEAR_RATIO or TICKS_PER_REV, or choose this motor's type in the Driver Hub configuration";
        }
        if (softwareControl && maxTps <= 0) {
            return "ENCODER_REVERSED needs the motor's top speed: set GEAR_RATIO (1, 3.7, 13.7 ...)";
        }
        if (maxTargetRpm > 0 && Math.abs(requestedRpm) > maxTargetRpm) {
            return String.format("%.0f RPM is more than this motor can reach (about %.0f RPM)", Math.abs(requestedRpm), maxTargetRpm);
        }
        return null;
    }

    /** Run at this speed (negative = the other way). Does nothing, and stops the motor, if the ticks per revolution are not known. */
    void setRpm(double rpm) {
        if (ticksPerRev <= 0 || tripped || (softwareControl && maxTps <= 0)) {
            motor.setPower(0);   // refuses to run: unknown ticks per revolution, or the cut-off has stopped it (stop() re-arms it)
            return;
        }
        if (rpm != targetRpm || runningSince < 0) {
            runningSince = now();
            overSince = -1;
            lowSince = -1;
            integral = 0;
            lastControlSec = -1;
            filteredTps = encSign * motor.getVelocity();
        }
        targetRpm = rpm;
        if (softwareControl) {
            // Start at the feedforward power at once (update() then corrects it every loop), so it runs even if update() is not called.
            double targetTps = rpm * ticksPerRev / 60.0;
            lastPower = Math.max(-1, Math.min(1, targetTps / maxTps));
            motor.setPower(lastPower);
        } else {
            motor.setVelocity(rpm * ticksPerRev / 60.0);
        }
    }

    /** Set the software controller's P and I gains, as multiples of the feedforward gain (Shoot / Intake pass their Panels settings every loop). */
    void setGains(double pRatio, double iRatio) {
        kPRatio = pRatio;
        kIRatio = iRatio;
    }

    /** One step of the software speed control: power = feedforward + P x error + I x integral, capped. Only used when encoderReversed. */
    private void control(double t) {
        double dt = lastControlSec < 0 ? 0.02 : t - lastControlSec;
        lastControlSec = t;
        if (dt <= 0) return;
        if (dt > 0.25) {          // a long pause between updates: do not trust the old integral
            integral = 0;
            dt = 0.02;
        }
        double targetTps = targetRpm * ticksPerRev / 60.0;
        double measuredTps = encSign * motor.getVelocity();                    // sign turned round: positive = the asked direction
        filteredTps += (measuredTps - filteredTps) * dt / (SPEED_FILTER_SEC + dt);
        double kF = 1.0 / maxTps, kP = kPRatio * kF, kI = kIRatio * kF;
        double error = targetTps - filteredTps;
        double iLimit = kI > 0 ? INTEGRAL_POWER_LIMIT / kI : 0;
        integral = Math.max(-iLimit, Math.min(iLimit, integral + error * dt));
        double power = kF * targetTps + kP * error + kI * integral;
        double cap = Math.min(1.0, POWER_CAP_FACTOR * Math.abs(kF * targetTps) + POWER_CAP_MARGIN);
        double sign = Math.signum(targetTps);
        power = sign * Math.max(0, Math.min(cap, power * sign));              // never the wrong way, never more than the cap
        lastPower = power;
        motor.setPower(power);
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
                    if (along < 0) {
                        trip(String.format("%s: the encoder counts the WRONG WAY (reads %.0f RPM, %.0f asked for, %.1f s after starting). Stopped. The motor's drive and its encoder disagree about direction (REVERSED flips both together, so it does not fix this). %s", label, along, asked, t - runningSince,
                                softwareControl ? "ENCODER_REVERSED is already on, so the sign is now wrong the other way: set ENCODER_REVERSED to false."
                                        : "Set ENCODER_REVERSED to true: the code then holds the speed itself with the sign turned round (or swap the motor's power wires and set REVERSED)."));
                    } else {
                        trip(String.format("%s: reads %.0f RPM, %.0f asked for, %.1f s after starting. Stopped. The speed is not being reached: the encoder cable may not be plugged into this motor's port, the wheel may be jammed, or the controller is not driving the motor (see the velocity PIDF line in Test Shoot).", label, along, asked, t - runningSince));
                    }
                }
            } else {
                lowSince = -1;
            }
        }

        if (tripMessage != null && along >= HEALTHY_FRACTION * asked) tripMessage = null;   // it ran properly: forget the old warning

        if (softwareControl && !tripped) control(t);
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
        return ticksPerRev <= 0 ? 0 : encSign * motor.getVelocity() * 60.0 / ticksPerRev;
    }

    void stop() {
        motor.setPower(0);
        targetRpm = 0;
        runningSince = -1;
        overSince = -1;
        lowSince = -1;
        tripped = false;   // re-armed: the next setRpm() may run (tripMessage stays until it runs healthily)
        integral = 0;
        lastControlSec = -1;
        lastPower = 0;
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
        return encSign * (motor.getCurrentPosition() - ticksOffset);
    }

    void zeroTicks() {
        ticksOffset = motor.getCurrentPosition();
    }
}
