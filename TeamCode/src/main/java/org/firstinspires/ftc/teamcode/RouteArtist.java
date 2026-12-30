package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Dropper;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/*
 * ROUTEARTIST: a six-path route from the Pedro Pathing export, with the dropper and the intake used between paths. Driven like the Trace routes
 * (RouteAutoBase: same INIT checks, same live safety stops, same red / blue switch ROTATE_180 in Panels > LeaveAndPark). In order:
 *
 *   path1   line   (57.9034, 6.3614, 90) -> (57.78, 11.059, 90)                  heading held at 90 (.constant(point1))
 *           wait SECTION_WAIT_SEC (1 s)
 *   path2   line   (57.78, 11.059, 90) -> (22.5579, 46.4895, 180)                heading 90 -> 180 (.linear)
 *           wait 1 s, DROPPER DOWN, wait 1 s
 *   path3   line   (22.5579, 46.4895) -> (11.3938, 46.4609)                      robot faces the way it drives (.tangent(), about 180)
 *           SHORTENED: the export ends at (7.8938, 46.4519). Here it stops 3.5 in sooner, as if the robot were PATH3_ROBOT_LENGTH_IN (23 in) long
 *           front to back instead of 16 in (the dropper is down by then). Only this path is shortened; path4 starts from the shortened end.
 *           wait 1 s, INTAKE IN for INTAKE_SEC (4 s), intake off, wait 1 s
 *   path4   line   (11.3938, 46.4609) -> (28.7986, 46.6296, 180)                 heading held at 180 (.constant(point4))
 *           wait 1 s, DROPPER UP, wait 1 s
 *   path5   curve  (28.7986, 46.6296, 180) -> (58.4805, 129.1579, -90),          two control points; heading 180 -> -90 (.linear, a 90 degree turn)
 *                  control points (0, 134.1198) and (65.6263, 86.3767)
 *           wait 1 s
 *   path6   line   (58.4805, 129.1579, -90) -> (11.7638, 121.5956, 0)            heading -90 -> 0 (.linear)
 *
 * The start is kept as exported: y = 6.3614 puts a 16 in robot's back edge 1.64 in past the wall line, inside the 2 in wall margin
 * (LeaveAndPark.WALL_TOLERANCE_IN), so there is only about 0.4 in of slack before the live wall check stops the robot.
 * The dropper is sent UP at START (it is not moved at INIT). The intake is switched off when the OpMode ends for any reason, including STOP.
 * Every path that has steps after it ends with the robot holding its end pose while the steps run. The route timeout counts driving only.
 *
 * ADDING THE SHOOTER LATER: put shootStep() into the list of steps after the path you want (see actionsAfterLeg below). It creates the
 * ShootSequence at INIT automatically (then the "shoot" motor must be in the configuration), runs it with the robot holding still, and
 * switches it off at the end of the OpMode. Its settings are in Panels under ShootSequence.
 */
@Configurable
@Autonomous(name = "ROUTEARTIST", group = "Competition")
public class RouteArtist extends RouteAutoBase {

    /** The wait between paths and between steps, seconds. */
    public static double SECTION_WAIT_SEC = 1.0;
    /** How long the intake runs after path 3, seconds. */
    public static double INTAKE_SEC = 4.0;
    /** Path 3 is shortened as if the robot were this long front to back, inches (the robot is LeaveAndPark.ROBOT_LENGTH_IN = 16 in). */
    public static double PATH3_ROBOT_LENGTH_IN = 23.0;

    private Dropper dropper;
    private Intake intake;
    private ShootSequence shootSequence; // only created if a shootStep() is in the list

    @Override
    protected String title() {
        return "ROUTEARTIST";
    }

    @Override
    protected boolean endsInZone() {
        return true;
    }

    @Override
    protected List<Leg> buildLegs() {
        // The export's numbers (red side). pose() turns them 180 degrees for blue when ROTATE_180 is set.
        double[] p2 = {22.5579, 46.4895};
        double[] p3 = path3End();

        Pose start = pose(57.9034, 6.3614, 90);
        Pose point1 = pose(57.78, 11.059, 90);
        Pose point2 = pose(p2[0], p2[1], 180);
        Pose point3 = pose(p3[0], p3[1], 180);   // heading not used: path 3 is tangent, path 4 holds point4's heading
        Pose point4 = pose(28.7986, 46.6296, 180);
        Pose point5Control1 = pose(0, 134.1198, 0);       // control points: their headings are not used
        Pose point5Control2 = pose(65.6263, 86.3767, 0);
        Pose point5 = pose(58.4805, 129.1579, -90);
        Pose point6 = pose(11.7638, 121.5956, 0);

        return Arrays.asList(
                line(start, point1, true),                                            // path1: line(start, point1).constant(point1)
                line(point1, point2, false),                                          // path2: line(point2Start, point2).linear(point2Start, point2)
                line(point2, point3, Heading.TANGENT),                                // path3: line(point2, point3).tangent(), shortened
                line(point3, point4, true),                                           // path4: line(point3, point4).constant(point4)
                curve(point4, point5Control1, point5Control2, point5, Heading.LINEAR), // path5: curve(point5Start, c1, c2, point5).linear(...)
                line(point5, point6, false));                                         // path6: line(point6Start, point6).linear(point6Start, point6)
    }

    /**
     * Where path 3 ends: the export's end (7.8938, 46.4519) moved back along the path by half the extra length, so the front of a
     * PATH3_ROBOT_LENGTH_IN robot stops where the front of the 16 in robot would have stopped. (23 - 16) / 2 = 3.5 in.
     */
    static double[] path3End() {
        double x0 = 22.5579, y0 = 46.4895, x1 = 7.8938, y1 = 46.4519;
        double len = Math.hypot(x1 - x0, y1 - y0);
        double cut = Math.max(0, (PATH3_ROBOT_LENGTH_IN - LeaveAndPark.ROBOT_LENGTH_IN) / 2.0);
        cut = Math.min(cut, len - 1.0); // never shorter than 1 in
        double f = (len - cut) / len;
        return new double[]{x0 + (x1 - x0) * f, y0 + (y1 - y0) * f};
    }

    // ---- what happens between the paths ----

    @Override
    protected List<Step> actionsAfterLeg(int leg) {
        switch (leg) {
            case 0: // after path 1
                return list(waitSec());
            case 1: // after path 2
                return list(waitSec(), dropperDownStep(), waitSec());
            case 2: // after path 3
                return list(waitSec(), intakeStep(), waitSec());
            case 3: // after path 4
                return list(waitSec(), dropperUpStep(), waitSec());
            case 4: // after path 5
                return list(waitSec());
            // Example for later: shoot after path 6 (the last path):  case 5: return list(waitSec(), shootStep());
            default: // after path 6: done
                return Collections.emptyList();
        }
    }

    private static List<Step> list(Step... steps) {
        return new ArrayList<>(Arrays.asList(steps));
    }

    private Step waitSec() {
        return waitStep("wait", () -> SECTION_WAIT_SEC);
    }

    private Step dropperDownStep() {
        return new Step() {
            public String label() { return "dropper DOWN"; }
            public void start() { dropper.down(); }
            public boolean update() { return true; } // the wait after it gives the servos time to get there (Dropper.MOVE_SEC = 0.5 s)
        };
    }

    private Step dropperUpStep() {
        return new Step() {
            public String label() { return "dropper UP"; }
            public void start() { dropper.up(); }
            public boolean update() { return true; }
        };
    }

    /** Intake in for INTAKE_SEC, then off. update() is called every loop so the intake's safety cut-off works. */
    private Step intakeStep() {
        return new Step() {
            final ElapsedTime t = new ElapsedTime();
            double sec;
            public String label() { return String.format("intake in (%.1f s left, %.0f RPM)", Math.max(0, sec - t.seconds()), intake.getRpm()); }
            public void start() { sec = INTAKE_SEC; t.reset(); intake.intakeIn(); }
            public boolean update() {
                intake.update();
                if (t.seconds() >= sec || intake.isTripped()) {
                    intake.stop();
                    return true;
                }
                return false;
            }
            public void cancel() { intake.stop(); }
        };
    }

    /** The shoot step (ShootSequence: shooter up to speed, intake feeds it, both off), with the robot holding still. Not used yet. */
    protected Step shootStep() {
        if (shootSequence == null) shootSequence = new ShootSequence(this);
        return new Step() {
            public String label() { return shootSequence.status(); }
            public void start() { shootSequence.start(); }
            public boolean update() { return shootSequence.update(); }
            public void cancel() { shootSequence.stop(); }
        };
    }

    // ---- hardware ----

    @Override
    protected void onInit() {
        dropper = new Dropper(hardwareMap);   // does not move the servos
        intake = new Intake(hardwareMap);
        for (int i = 0; i < 6; i++) actionsAfterLeg(i); // builds the steps once at INIT, so a shootStep() creates its hardware now, not at START
    }

    @Override
    protected void initTelemetry() {
        double waits = 0;
        for (int i = 0; i < 6; i++) {
            for (Step st : actionsAfterLeg(i)) if (st.label().startsWith("wait")) waits += SECTION_WAIT_SEC;
        }
        telemetry.addLine(String.format("Steps: dropper DOWN after path 2, intake %.1f s after path 3, dropper UP after path 4; %.1f s waits + %.1f s intake.",
                INTAKE_SEC, waits, INTAKE_SEC));
        double[] p3 = path3End();
        telemetry.addLine(String.format("Path 3 shortened for a %.0f in robot: ends at (%.2f, %.2f) instead of (7.89, 46.45).", PATH3_ROBOT_LENGTH_IN, p3[0], p3[1]));
        telemetry.addData("dropper", dropper.describe() + " (goes UP at START)");
        if (intake.problem() != null) telemetry.addData("INTAKE PROBLEM", intake.problem());
        if (shootSequence != null) shootSequence.initTelemetry();
    }

    @Override
    protected void beforeRoute() {
        dropper.up();
    }

    @Override
    protected void onFinish() {
        intake.stop();
        if (shootSequence != null) shootSequence.stop();
    }
}
