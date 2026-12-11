package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The intake: one motor held at INTAKE_RPM (900) on velocity control (the motor controller holds the speed), in or out.
 * Works the same from any OpMode, autonomous or teleop: create it with the hardware map, call intakeIn() / intakeOut() / stop().
 */
@Configurable
public class Intake {

    // Hardware configuration name (must match the Driver Hub configuration, case-sensitive)
    public static final String MOTOR_NAME = "intake";

    // --- Tunable constants (live-editable in Panels; the two REVERSED / TICKS ones are read when the Intake is created) ---
    public static double INTAKE_RPM = 900;

    /** true if "in" spins the wrong way: flip it here instead of swapping wires. */
    public static boolean REVERSED = false;

    /**
     * The gear ratio printed on the goBILDA Yellow Jacket (1, 3.7, 5.2, 13.7, 19.2, 26.9, 50.9, 99.5 or 139): the encoder counts per revolution and the
     * top speed are then taken from goBILDA's spec (YellowJacket.java), whatever motor type the Driver Hub configuration says. 0 = not given.
     */
    public static double GEAR_RATIO = 0;

    /** Encoder ticks per OUTPUT revolution, if you measured them (Test Intake: X, turn the wheel one turn by hand). Wins over GEAR_RATIO. 0 = not given. */
    public static double TICKS_PER_REV = 0;

    /**
     * true = when GEAR_RATIO names the motor, give the hub's velocity controller gains worked out from that motor's spec (feedforward F = 32767 / top speed in
     * ticks per second, P = 0.1 F, I = 0.1 P, D = 0) instead of the ones it derives from the Driver Hub motor type, which may describe a different motor
     * and can leave the controller pushing at full power whatever the target. false = leave the hub's own gains. Read at INIT.
     */
    public static boolean SET_VELOCITY_PIDF = true;

    /**
     * true if this motor's ENCODER counts the opposite way to the way the motor drives (the SHOOT PROBLEM / INTAKE PROBLEM message says "the encoder counts the
     * WRONG WAY"). REVERSED cannot fix that (it flips the drive and the encoder together) and the hub's own speed control would run away at full power, so with
     * this on the code holds the speed itself, with the sign turned round (VelocityMotor). Needs GEAR_RATIO (for the motor's top speed). Read at INIT.
     */
    public static boolean ENCODER_REVERSED = false;

    /** Software speed control (only with ENCODER_REVERSED): P and I gains as multiples of the feedforward gain. Live-editable. Raise P for a stiffer hold, lower it if the speed hunts. */
    public static double SPEED_KP_RATIO = 1.0;
    public static double SPEED_KI_RATIO = 1.0;

    private final VelocityMotor motor;

    public Intake(HardwareMap hardwareMap) {
        motor = new VelocityMotor(hardwareMap, MOTOR_NAME, REVERSED, GEAR_RATIO, TICKS_PER_REV, false, SET_VELOCITY_PIDF, ENCODER_REVERSED);
    }

    /** Run inward at INTAKE_RPM. */
    public void intakeIn() {
        motor.setRpm(INTAKE_RPM);
    }

    /** Run outward (reject) at INTAKE_RPM. */
    public void intakeOut() {
        motor.setRpm(-INTAKE_RPM);
    }

    /** Stop. Safe to call any time. */
    public void stop() {
        motor.stop();
    }

    /** Measured intake speed, RPM (negative = running outward). */
    public double getRpm() {
        return motor.getRpm();
    }

    /**
     * Safety cut-off: call EVERY loop while it may be running. If the wheel runs far faster than asked, or is not turning at the asked speed a
     * moment after starting (usually: the encoder cable is not plugged into this motor's port), the motor is stopped and problem() says why.
     */
    public void update() {
        motor.setGains(SPEED_KP_RATIO, SPEED_KI_RATIO);
        motor.update();
    }

    /** true while the safety cut-off has the motor stopped (until stop() is called). */
    public boolean isTripped() {
        return motor.isTripped();
    }

    /** null if all is well, else what is wrong with the motor set-up (for the screen). */
    public String problem() {
        return motor.problem(INTAKE_RPM);
    }

    /** The hub's velocity PIDF gains now (F should be about 11.7 for a goBILDA motor) and whether the code set them, for the screen. */
    public String describePidf() {
        return motor.describePidf();
    }

    /** Where the ticks per revolution came from and its value, for the screen. */
    public String describe() {
        return motor.describe();
    }

    /** Raw encoder count since zeroTicks(): turn the wheel exactly one revolution by hand to measure the ticks per revolution. */
    public double ticks() {
        return motor.ticks();
    }

    public void zeroTicks() {
        motor.zeroTicks();
    }
}
