package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Route of Auto4.0: the user's Pedro Visualizer export of 2026-12-16. Waypoints and curves are the
 * export's, with these differences:
 * <ul>
 * <li>The export was drawn for a 16.44 in long robot; ours is 18.88 in. Against the wall its center is at
 *     y 9.439, so the start (8.2201) and the Garden (7.7709) both move up 1.2189 in, and 202's second
 *     control point moves 4.3 in away from the HIVE (x 24.8446): 2.1 in clear instead of 0.2 (simulated).
 * <li>Each path starts at the measured pose. The lowered scoop stops the robot about 9.5 in short of
 *     the Far flower point and 8 in short of the Side flower point (both lie past the contact, so the
 *     robot presses in), so 406 and 911 start there, go 4 in straight back, then join the export.
 * <li>303, 507: the turn ends at {@link #FAR_SQUARE_BY} / {@link #PARTNER_SQUARE_BY} of the path, not
 *     at its end. The export still turned when the Far flower stops the robot (10 deg off), and on
 *     507 put a corner 1.7 in into the alliance wall.
 * <li>810 joins the flower's axis before the contact, then goes straight in. The export was 3.6 in
 *     beside the axis and 12 deg off it at the contact.
 * <li>608 and 709 are one path, without a stop. 1012 slows down before the partner.
 * </ul>
 */
final class Auto4Route extends TipsRoute {
    // Volley RPM by distance to the target. 126-127 cm: the 3Tips preload value (126 cm). Garden and Far
    // are shot from 84 and 88 cm, closer than any measured spot: they hold the value measured at 104 cm,
    // the closest one, like the TeleOp table does below its range. Check these two on the robot first.
    private static final ShotRpm RPM = new ShotRpm(3275, 3175, 3175, 3275, 3275);

    static final double FAR_SQUARE_BY = 0.5;
    static final double PARTNER_SQUARE_BY = 0.6;
    static final double FLOWER_APPROACH_SPEED = 35;
    static final double FLOWER_BACK_OUT_INCHES = 4;
    // 1012 is split here, about 8 in before the robot's rear reaches the partner.
    static final double PARK_SLOW_FROM = 0.6;
    static final double PARK_PUSH_SPEED = 30;

    final Pose start, garden, gardenShot, farFlower, farShot, partner, partnerAvoid, partnerShot, sideFlower, sideShot, end;

    Auto4Route(boolean blue) {
        super(blue, RPM);
        start = pose(54.3656, 9.439, 270);
        garden = pose(7.4252, 8.9898, 270);
        gardenShot = pose(39.2847, 109.6207, 125);
        farFlower = pose(46.4937, 133.9645, 90);
        farShot = pose(43.6243, 113.7743, 115);
        partner = pose(6.8888, 103.4346, 270);
        partnerAvoid = pose(32.5768, 99.9892, 270);
        partnerShot = pose(25.5987, 21.5329, 226.1948);
        sideFlower = pose(7.9587, 46.6826, 180);
        sideShot = pose(25.4843, 21.8604, 220);
        end = pose(6.7981, 102.4736, 270);
    }

    @Override
    Pose start() {
        return start;
    }

    // The Garden shot spot is 28 in from the Far flower: the scoop comes down on the way.
    @Override
    boolean backsOffBeforeFarScoop() {
        return false;
    }

    @Override
    boolean parksInOnePath() {
        return true;
    }

    // Longer ways than 3.0: 303 starts 28 in from the Far flower, 202 is 112 in long and turns 145 deg.
    @Override
    double flowerTimeoutSeconds() {
        return 3.6;
    }

    @Override
    double shotTimeoutSeconds() {
        return 6;
    }

    /** 101 */
    @Override
    Path gardenPickup() {
        return Paths.curve(start, pose(32.3294, 11.2633, 0), pose(12.8086, 23.6391, 0), garden).constant(garden);
    }

    /** 202 */
    @Override
    Path gardenToShot(Pose from) {
        return Paths.curve(from, pose(48.8773, 31.5135, 0), pose(20.5, 100.0776, 0), gardenShot).linear(from, gardenShot);
    }

    /** 303 */
    @Override
    Path farPickup(Pose from) {
        return cap(Paths.curve(from, pose(47.6321, 113.4409, 0), farFlower).linear(from, farFlower, FAR_SQUARE_BY),
                FLOWER_APPROACH_SPEED);
    }

    /** 406. The control point is the one of the export's curve cut where the FLOWER stops the robot. */
    @Override
    Path farExit(Pose from) {
        Pose out = behind(from);
        return Paths.path(Paths.line(from, out).constant(out),
                Paths.curve(out, pose(45.974, 118.0306, 0), farShot).linear(out, farShot));
    }

    /** 507 */
    @Override
    Path partnerPickup(Pose from) {
        return Paths.curve(from, pose(21.9799, 121.0748, 0), pose(7.1599, 122.4765, 0), partner)
                .linear(from, partner, PARTNER_SQUARE_BY);
    }

    /** 608 and 709 */
    @Override
    Path partnerExit(Pose from) {
        return Paths.path(Paths.curve(from, pose(8.3269, 111.0268, 0), partnerAvoid).constant(partnerAvoid),
                Paths.curve(partnerAvoid, pose(30.6492, 67.4317, 0), pose(33.954, 56.2252, 0), partnerShot)
                        .linear(partnerAvoid, partnerShot));
    }

    /** 810 */
    @Override
    Path sidePickup(Pose from) {
        Pose axis = pose(22, 46.6826, 180);
        return Paths.path(Paths.curve(from, pose(25, 36, 0), pose(27.5, 46.6826, 0), axis).linear(from, axis),
                cap(Paths.line(axis, sideFlower).constant(sideFlower), FLOWER_APPROACH_SPEED));
    }

    /** 911 */
    @Override
    Path sideExit(Pose from) {
        Pose out = behind(from);
        return Paths.path(Paths.line(from, out).constant(out),
                Paths.curve(out, pose(24, asRed(from).y(), 0), pose(22.9931, 43.5556, 0), sideShot).linear(out, sideShot));
    }

    /** 1012: the export's curve, cut in two so that only the push is slow. */
    @Override
    Path park(Pose from) {
        double t = PARK_SLOW_FROM;
        Pose c1 = pose(20.2455, 47.5552, 0), c2 = pose(5.6402, 53.7903, 0);
        Pose a = mix(from, c1, t), b = mix(c1, c2, t), c = mix(c2, end, t);
        Pose ab = mix(a, b, t), bc = mix(b, c, t), cut = mix(ab, bc, t);
        return Paths.path(Paths.curve(from, a, ab, cut).constant(end),
                cap(Paths.curve(cut, bc, c, end).constant(end), PARK_PUSH_SPEED));
    }

    private static Pose behind(Pose p) {
        return new Pose(p.x() - FLOWER_BACK_OUT_INCHES * Math.cos(p.heading()),
                p.y() - FLOWER_BACK_OUT_INCHES * Math.sin(p.heading()), p.heading());
    }

    private static Pose mix(Pose a, Pose b, double t) {
        return new Pose(a.x() + (b.x() - a.x()) * t, a.y() + (b.y() - a.y()) * t, a.heading());
    }
}
