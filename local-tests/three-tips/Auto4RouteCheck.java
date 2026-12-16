package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import java.util.function.Function;

/** Auto4.0 against the Visualizer export it came from, and against what made the export itself fail. */
public final class Auto4RouteCheck {
    // Where the lowered scoop stops the robot at each FLOWER (measured on the robot, red).
    static final double FAR_CONTACT_Y = 124.46, SIDE_CONTACT_X = 16.15;
    // Robot footprint, 479.5 x 348.2 mm (in).
    static final double HALF_LENGTH = 9.439, HALF_WIDTH = 6.854;
    static int checks;

    static void that(boolean ok, String message) {
        checks++;
        if (!ok) throw new AssertionError(message);
    }

    static double degrees(double a, double b) {
        return Math.abs(Math.toDegrees(Math.IEEEremainder(a - b, 2 * Math.PI)));
    }

    static void at(Pose p, double x, double y, double heading, String name) {
        that(Math.hypot(p.x() - x, p.y() - y) < 1e-3 && degrees(p.heading(), Math.toRadians(heading)) < 1e-3,
                name + " is " + p + ", export has " + x + ", " + y + ", " + heading);
    }

    static Pose mirror(Pose p) {
        return new Pose(141.5 - p.x(), 141.5 - p.y(), p.heading() + Math.PI);
    }

    /** Same path for blue, no jump in position, from the given start to the given end. */
    static Path path(String name, Function<Auto4Route, Function<Pose, Path>> step, Pose from, Pose to) {
        Path red = step.apply(new Auto4Route(false)).apply(from), blue = step.apply(new Auto4Route(true)).apply(mirror(from));
        Pose last = red.get(0);
        that(Math.hypot(last.x() - from.x(), last.y() - from.y()) < 1e-6, name + " does not start at the robot");
        for (int i = 0; i <= 400; i++) {
            double t = i / 400.0;
            Pose p = red.get(t), b = blue.get(t), m = mirror(p);
            that(Math.hypot(b.x() - m.x(), b.y() - m.y()) < 1e-6 && degrees(b.heading(), m.heading()) < 1e-6, name + " blue mirror at " + t);
            that(Math.hypot(p.x() - last.x(), p.y() - last.y()) < 2, name + " jumps at " + t);
            last = p;
        }
        that(Math.hypot(last.x() - to.x(), last.y() - to.y()) < 1e-6 && degrees(last.heading(), to.heading()) < 1e-6, name + " ends at " + last);
        return red;
    }

    /** Smallest gap between the footprint and the red HIVE frame (x 46-48.6, y 50-91.4), along the axes of both. */
    static double hiveGap(Path path) {
        double least = 1e9;
        for (int i = 0; i <= 400; i++) {
            Pose p = path.get(i / 400.0);
            double c = Math.cos(p.heading()), s = Math.sin(p.heading()), dx = 47.3 - p.x(), dy = 70.7 - p.y(), hx = 1.3, hy = 20.7;
            double gap = Math.max(
                    Math.max(Math.abs(dx) - hx - HALF_LENGTH * Math.abs(c) - HALF_WIDTH * Math.abs(s),
                            Math.abs(dy) - hy - HALF_LENGTH * Math.abs(s) - HALF_WIDTH * Math.abs(c)),
                    Math.max(Math.abs(dx * c + dy * s) - HALF_LENGTH - hx * Math.abs(c) - hy * Math.abs(s),
                            Math.abs(dy * c - dx * s) - HALF_WIDTH - hx * Math.abs(s) - hy * Math.abs(c)));
            least = Math.min(least, gap);
        }
        return least;
    }

    /** How far the footprint's worst corner is inside the red alliance wall (x = 0). */
    static double intoWall(Path path) {
        double worst = 0;
        for (int i = 0; i <= 400; i++) {
            Pose p = path.get(i / 400.0);
            double reach = HALF_LENGTH * Math.abs(Math.cos(p.heading())) + HALF_WIDTH * Math.abs(Math.sin(p.heading()));
            worst = Math.max(worst, reach - p.x());
        }
        return worst;
    }

    public static void main(String[] args) {
        Auto4Route r = new Auto4Route(false);
        at(r.start, 54.3656, 8.2201 + 1.2189, 270, "start");
        that(Math.abs(r.start.y() - HALF_LENGTH) < 1e-6, "the start is not against the wall");
        at(r.garden, 7.4252, 7.7709 + 1.2189, 270, "101");
        at(r.gardenShot, 39.2847, 109.6207, 125, "202");
        at(r.farFlower, 46.4937, 133.9645, 90, "303");
        at(r.farShot, 43.6243, 113.7743, 115, "406");
        at(r.partner, 6.8888, 103.4346, 270, "507");
        at(r.partnerAvoid, 32.5768, 99.9892, 270, "608");
        at(r.partnerShot, 25.5987, 21.5329, 226.1948, "709");
        at(r.sideFlower, 7.9587, 46.6826, 180, "810");
        at(r.sideShot, 25.4843, 21.8604, 220, "911");
        at(r.end, 6.7981, 102.4736, 270, "1012");

        Pose farContact = new Pose(46.5, FAR_CONTACT_Y, Math.PI / 2), sideContact = new Pose(SIDE_CONTACT_X, 46.6183, Math.PI);
        path("101", a -> from -> a.gardenPickup(), r.start, r.garden);
        Path lane = path("202", a -> a::gardenToShot, r.garden, r.gardenShot);
        Path far = path("303", a -> a::farPickup, r.gardenShot, r.farFlower);
        path("406", a -> a::farExit, farContact, r.farShot);
        Path partner = path("507", a -> a::partnerPickup, r.farShot, r.partner);
        Path near = path("608 + 709", a -> a::partnerExit, r.partner, r.partnerShot);
        Path side = path("810", a -> a::sidePickup, r.partnerShot, r.sideFlower);
        path("911", a -> a::sideExit, sideContact, r.sideShot);
        path("1012", a -> a::park, r.sideShot, r.end);

        // At the contact the robot must already be square and on the FLOWER's axis, or ThreeTipsAuto
        // (8 deg, 2 in) never takes it as arrived and stops the whole auto.
        for (int i = 0; i <= 400; i++) {
            Pose p = far.get(i / 400.0), q = side.get(i / 400.0);
            if (p.y() >= FAR_CONTACT_Y - 1) that(degrees(p.heading(), r.farFlower.heading()) < 1 && Math.abs(p.x() - r.farFlower.x()) < 1, "303 not square at " + p);
            if (q.x() <= SIDE_CONTACT_X + 1) that(degrees(q.heading(), r.sideFlower.heading()) < 1 && Math.abs(q.y() - r.sideFlower.y()) < 0.5, "810 not square at " + q);
        }
        that(hiveGap(lane) > 2 && hiveGap(near) > 2, "HIVE gap: 202 " + hiveGap(lane) + ", 608 + 709 " + hiveGap(near));
        that(intoWall(partner) < 0.25, "507 goes " + intoWall(partner) + " in into the alliance wall");
        System.out.println("Passed " + checks + " Auto4.0 checks: export waypoints, blue mirror, square at both FLOWERS, 507 "
                + String.format("%.2f in into the wall, HIVE gap %.2f in on 202 and %.2f in on 709.", intoWall(partner), hiveGap(lane), hiveGap(near)));
    }
}
