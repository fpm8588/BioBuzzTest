package org.firstinspires.ftc.teamcode.subsystems;

/**
 * goBILDA 5202 / 5203 series Yellow Jacket planetary gear motors: the encoder counts per OUTPUT shaft revolution and the no-load speed of each
 * gear ratio. Every Yellow Jacket's encoder counts 28 per MOTOR-shaft revolution (before the gearbox), so the counts per output revolution
 * are 28 x the real (not the rounded, nominal) gear ratio, which is why 3.7:1 is 103.8 and not 103.6.
 *
 * This is what the RPM maths needs. The Driver Hub configuration's motor type can say a different ratio from the motor that is really on the
 * robot (FTCLib's docs note the goBILDA types do not carry the ratio), and then the RPM is wrong by the ratio between the two. Naming the
 * ratio in code (Shoot.GEAR_RATIO / Intake.GEAR_RATIO) avoids that.
 *
 * Source of the numbers: the goBILDA spec sheets as published (1:1, 3.7:1 and 13.7:1 cross-checked against a public team's repo, CyberCoyotes'
 * 2026-2027 BIOBUZZ, which uses 28, 103.8 and 384.5 and free speeds of 6000, 1620 and 435 RPM; 99.5:1 and 139:1 against goBILDA's listings).
 * goBILDA's site could not be opened from the build session, so CHECK YOUR MOTOR'S LABEL AND SPEC SHEET, and use the hand-turn check in Test Shoot /
 * Test Intake to confirm the counts on the real motor.
 */
public final class YellowJacket {

    /** The motor is only asked for this fraction of its no-load speed: it needs headroom to hold a speed under load (the public team above uses 0.9). */
    public static final double MAX_TARGET_FRACTION = 0.9;

    public final double nominalRatio;
    public final double ticksPerOutputRev;
    public final double freeSpeedRpm;

    private YellowJacket(double nominalRatio, double ticksPerOutputRev, double freeSpeedRpm) {
        this.nominalRatio = nominalRatio;
        this.ticksPerOutputRev = ticksPerOutputRev;
        this.freeSpeedRpm = freeSpeedRpm;
    }

    /** The highest speed worth asking this motor for, RPM. */
    public double maxTargetRpm() {
        return freeSpeedRpm * MAX_TARGET_FRACTION;
    }

    private static final YellowJacket[] TABLE = {
            new YellowJacket(1.0, 28.0, 6000),
            new YellowJacket(3.7, 103.8, 1620),
            new YellowJacket(5.2, 145.1, 1150),
            new YellowJacket(13.7, 384.5, 435),
            new YellowJacket(19.2, 537.7, 312),
            new YellowJacket(26.9, 751.8, 223),
            new YellowJacket(50.9, 1425.1, 117),
            new YellowJacket(99.5, 2786.2, 60),
            new YellowJacket(139.0, 3892.0, 43),
    };

    /** The motor with this gear ratio as printed on it (1, 3.7, 5.2, 13.7 ...), or null if it is not in the table. Matches within 2 %. */
    public static YellowJacket forRatio(double nominalRatio) {
        for (YellowJacket m : TABLE) {
            if (Math.abs(m.nominalRatio - nominalRatio) <= 0.02 * m.nominalRatio) return m;
        }
        return null;
    }

    /** The ratios in the table, for messages. */
    public static String knownRatios() {
        StringBuilder sb = new StringBuilder();
        for (YellowJacket m : TABLE) sb.append(sb.length() == 0 ? "" : ", ").append(m.nominalRatio == Math.rint(m.nominalRatio) ? String.valueOf((int) m.nominalRatio) : String.valueOf(m.nominalRatio));
        return sb.toString();
    }
}
