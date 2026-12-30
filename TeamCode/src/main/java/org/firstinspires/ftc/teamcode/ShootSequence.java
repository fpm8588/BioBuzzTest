package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shoot;

/**
 * The shoot step used by the autos that shoot first (Trace3Shoot, Trace4). The robot stands still while:
 *   1. the shooter spins up to Shoot.SHOOT_RPM;
 *   2. the intake starts when at least SPIN_UP_MIN_SEC have passed since the shooter started AND the shooter is up to speed (or
 *      SPIN_UP_MAX_SEC has passed, so a shooter that never gets there does not hold the auto up for ever);
 *   3. the intake runs in at Intake.INTAKE_RPM for INTAKE_SEC, feeding the game pieces to the shooter, which keeps spinning;
 *   4. both are switched off.
 *
 * Create it at INIT (a missing motor then fails at INIT, not at START), call run() when it is time, and stop() when the OpMode ends.
 * The three settings are in Panels (class ShootSequence) and apply to every auto that uses it.
 */
@Configurable
public class ShootSequence {

    /** How long the intake runs, seconds. */
    public static double INTAKE_SEC = 6.0;

    /** The intake never starts sooner than this after the shooter starts, even if the shooter is already up to speed, seconds. Raise it for a longer wait. */
    public static double SPIN_UP_MIN_SEC = 3.0;

    /**
     * Longest wait for the shooter to reach speed before the intake starts anyway, seconds (counted from the shooter starting; if it is
     * less than SPIN_UP_MIN_SEC the minimum wins). Set both to 0 to start the intake at once.
     */
    public static double SPIN_UP_MAX_SEC = 5.0;

    private final LinearOpMode opMode;
    private final Shoot shoot;
    private final Intake intake;

    public ShootSequence(LinearOpMode opMode) {
        this.opMode = opMode;
        shoot = new Shoot(opMode.hardwareMap);
        intake = new Intake(opMode.hardwareMap);
    }

    /** Lines for the INIT screen: what it will do, and any problem with the two motors' set-up. */
    public void initTelemetry() {
        opMode.telemetry.addLine(String.format("Shoot: shooter at %.0f RPM, %.1f s later the intake at %.0f RPM for %.1f s, then both off.",
                Shoot.SHOOT_RPM, SPIN_UP_MIN_SEC, Intake.INTAKE_RPM, INTAKE_SEC));
        opMode.telemetry.addData("shoot motor", shoot.describe());
        opMode.telemetry.addData("intake motor", intake.describe());
        if (shoot.problem() != null) opMode.telemetry.addData("SHOOT PROBLEM", shoot.problem());
        if (intake.problem() != null) opMode.telemetry.addData("INTAKE PROBLEM", intake.problem());
    }

    private enum Phase { IDLE, SPIN_UP, FEED, DONE }

    private Phase phase = Phase.IDLE;
    private final ElapsedTime timer = new ElapsedTime();

    /**
     * Do the whole step, blocking (the robot must be standing still with nothing else to update, as at the start of Trace3Shoot and Trace4).
     * Returns when it is done, or at once if STOP is pressed (call stop() afterwards in any case).
     */
    public void run() {
        start();
        while (opMode.opModeIsActive() && !update()) {
            opMode.telemetry.addData("state", status());
            opMode.telemetry.addData("shoot RPM", "%.0f (target %.0f)", shoot.getRpm(), Shoot.SHOOT_RPM);
            if (phase == Phase.FEED) opMode.telemetry.addData("intake RPM", "%.0f (target %.0f)", intake.getRpm(), Intake.INTAKE_RPM);
            opMode.telemetry.update();
            opMode.sleep(20);
        }
        if (shoot.isTripped()) {
            // The safety cut-off stopped the shooter (see SHOOT PROBLEM): the intake was not fed (or was stopped), go on.
            opMode.telemetry.addData("SHOOT PROBLEM", shoot.problem());
            opMode.telemetry.update();
        }
    }

    /**
     * The same step without blocking, for an OpMode that must keep doing other things each loop (for example keep the follower holding the
     * robot still, as a step between legs of a route). Call start() once, then update() every loop until it returns true. stop() at any time
     * switches both motors off.
     */
    public void start() {
        timer.reset();
        shoot.spin();
        phase = Phase.SPIN_UP;
    }

    /** One loop of the step; returns true when it is finished (both motors are then off). */
    public boolean update() {
        switch (phase) {
            case SPIN_UP: {
                // 1. Shooter on. Wait at least SPIN_UP_MIN_SEC, and then until it is up to speed (but no longer than SPIN_UP_MAX_SEC).
                shoot.update();
                if (shoot.isTripped()) {
                    // The safety cut-off stopped the shooter (see SHOOT PROBLEM): feeding the intake would be pointless, so the step ends.
                    stop();
                    phase = Phase.DONE;
                    return true;
                }
                double t = timer.seconds();
                if (t >= SPIN_UP_MIN_SEC && (t >= SPIN_UP_MAX_SEC || shoot.isAtSpeed())) {
                    // 2. Intake on for INTAKE_SEC, shooter still spinning.
                    timer.reset();
                    intake.intakeIn();
                    phase = Phase.FEED;
                }
                return false;
            }
            case FEED:
                shoot.update();
                intake.update();
                if (shoot.isTripped() || timer.seconds() >= INTAKE_SEC) {
                    // 3. Both off.
                    stop();
                    phase = Phase.DONE;
                    return true;
                }
                return false;
            case DONE:
                return true;
            default: // IDLE: not started
                return false;
        }
    }

    /** What the step is doing, for the screen. */
    public String status() {
        switch (phase) {
            case SPIN_UP:
                return String.format("spinning up the shooter: %.1f s", timer.seconds());
            case FEED:
                return String.format("intake running: %.1f s left", Math.max(0, INTAKE_SEC - timer.seconds()));
            case DONE:
                return "shoot step done";
            default:
                return "shoot step not started";
        }
    }

    /** Switch the shooter and the intake off. Safe to call any time, any number of times. */
    public void stop() {
        shoot.stop();
        intake.stop();
    }
}
