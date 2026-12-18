package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Pedro poses use red-side inches and degrees. Blue rotates 180 degrees about field center. */
abstract class AutoRoute {
    private static final double FIELD_SIZE_INCHES = 141.5;
    private static final PoseFactory P = PoseFactory.degrees();
    private final boolean blue;

    private AutoRoute(boolean blue) {
        this.blue = blue;
    }

    final Pose pose(double x, double y, double degrees) {
        return blue ? P.of(FIELD_SIZE_INCHES - x, FIELD_SIZE_INCHES - y, degrees + 180) : P.of(x, y, degrees);
    }

    final Pose asRed(Pose pose) {
        return blue ? P.of(FIELD_SIZE_INCHES - pose.x(), FIELD_SIZE_INCHES - pose.y(),
                Math.toDegrees(pose.heading()) - 180) : pose;
    }

    static Path cap(Path path, double inchesPerSecond) {
        return path.with(Constants.foresightConfig.maxVelocityConstraint.at(inchesPerSecond));
    }

    static final class ParkOnly extends AutoRoute {
        final Pose start, end;

        ParkOnly(boolean blue) {
            super(blue);
            start = pose(9.7407, 134.4633, 90);
            end = pose(9.8867, 114.8551, 0);
        }

        Path park() {
            return Paths.line(start, end).constant(end);
        }
    }

    static final class TwoTips extends AutoRoute {
        final Pose start, garden, gardenShot, farStart, farFlower, farShot, sideFlower, sideShot, end;

        TwoTips(boolean blue) {
            super(blue);
            start = pose(54.3656, 9.439, 270);
            garden = pose(6.9632, 9.9654, 270);
            gardenShot = pose(55.4026, 123.3594, 270);
            farStart = pose(55.4026, 123.3594, 70);
            farFlower = pose(46.5317, 134.4926, 90);
            farShot = pose(36.9136, 123.0785, 90);
            sideFlower = pose(9.608, 46.9503, 180);
            sideShot = pose(49.0151, 122.846, 160);
            end = pose(11.9513, 94.5223, 0.1336);
        }

        Path gardenPickup() {
            return Paths.curve(start, pose(37.7001, 12.3667, 0),
                    pose(7.6473, 26.5441, 0), garden).constant(garden);
        }

        Path gardenToShot() {
            return Paths.curve(garden, pose(36.8968, 7.2044, 0),
                    pose(32.8276, 32.5069, 0),
                    pose(16.8194, 115.9993, 0), gardenShot).constant(gardenShot);
        }

        Path farPickup() {
            return Paths.curve(farStart, pose(46.7785, 115.6932, 0), farFlower)
                    .linear(farStart, farFlower);
        }

        Path farExit() {
            return Paths.curve(farFlower, pose(46.4937, 125, 0), farShot).constant(farShot);
        }

        Path sidePickup() {
            return Paths.curve(farShot, pose(22.6382, 85.4818, 0),
                    pose(43.7826, 44.6638, 0), sideFlower)
                    .linear(farShot, sideFlower);
        }

        Path sideExit() {
            return Paths.curve(sideFlower, pose(46.1101, 42.6882, 0),
                    pose(16.8431, 107.3396, 0), sideShot)
                    .linear(sideFlower, sideShot);
        }

        Path park() {
            return Paths.curve(sideShot, pose(36.1682, 94.5788, 0), end).reverseTangent();
        }
    }

    static final class ThreeTips extends AutoRoute {
        final Pose start, garden, gardenShot, farFlower, farShot, partner, partnerShot, sideFlower, sideShot, square, end;

        ThreeTips(boolean blue) {
            super(blue);
            start = pose(54.3656, 9.439, 270);
            garden = pose(6.9632, 9.9654, 270);
            gardenShot = pose(46.5, 121.8, 90);
            farFlower = pose(46.53, 134.49, 90);
            farShot = pose(34.7, 122.7, 90);
            partner = pose(8, 103.4, 270);
            partnerShot = pose(33.2, 26.8, 270);
            sideFlower = pose(9.035, 46.6183, 180);
            sideShot = pose(27.7, 32.1, 180);
            square = pose(8, 64, 270);
            end = pose(8, 88.5, 270);
        }

        Path farScoopClearance(Pose from) {
            double retreat = 10.0 / 2.54;
            Pose back = new Pose(from.x() - retreat * Math.cos(from.heading()),
                    from.y() - retreat * Math.sin(from.heading()), from.heading());
            return cap(Paths.line(from, back).constant(back), 20);
        }

        Path gardenPickup() {
            return Paths.curve(start, pose(37.7001, 12.3667, 0), pose(7.6473, 26.5441, 0), garden).constant(garden);
        }

        // Turn while traversing the open x=30.5 lane. Arrive already facing the Far flower.
        Path gardenToShot(Pose from) {
            Pose lane = pose(30.5, 42, 270), top = pose(30.5, 98, 90);
            return Paths.path(Paths.curve(from, pose(25, 10, 0), pose(30.5, 22, 0), lane).constant(lane),
                    Paths.line(lane, top).linear(lane, top),
                    Paths.curve(top, pose(30.5, 110, 0), pose(46.5, 114, 0), gardenShot).constant(gardenShot));
        }

        Path farPickup(Pose from) {
            return cap(Paths.line(from, farFlower).constant(farFlower), 35);
        }

        // Leave each FLOWER on its own axis before turning away; start at measured contact, not beyond the wall.
        Path farExit(Pose from) {
            return Paths.curve(from, pose(asRed(from).x(), 116, 0), pose(40, 121, 0), farShot).constant(farShot);
        }

        Path partnerPickup(Pose from) {
            Pose midway = pose(23.5, 122, 10), aligned = pose(12, 115, 270);
            return Paths.path(cap(Paths.curve(from, pose(30, 123, 0), midway).linear(from, midway), 24),
                    cap(Paths.curve(midway, pose(19, 122, 0), pose(14, 118, 0), aligned)
                            .linear(midway, aligned), 24),
                    Paths.curve(aligned, pose(9, 112, 0), pose(8, 107, 0), partner).constant(partner));
        }

        Path partnerExit(Pose from) {
            return Paths.curve(from, pose(asRed(from).x(), 119, 0), pose(44, 102, 0),
                    pose(34, 103, 0), partnerShot).constant(partnerShot);
        }

        Path sidePickup(Pose from) {
            Pose axis = pose(22, 46.6183, 180);
            return Paths.path(Paths.curve(from, pose(31, 39, 0), pose(27, 46.6183, 0), axis).linear(from, axis),
                    cap(Paths.line(axis, sideFlower).constant(sideFlower), 35));
        }

        Path sideExit(Pose from) {
            return Paths.curve(from, pose(28, asRed(from).y(), 0), pose(26, 36, 0), sideShot).constant(sideShot);
        }

        Path lineUp(Pose from) {
            Pose turned = pose(19, 56, 270);
            return Paths.path(Paths.curve(from, pose(30, 44, 0), pose(24, 52, 0), turned).linear(from, turned),
                    cap(Paths.curve(turned, pose(14, 59, 0), pose(8, 60, 0), square).constant(square), 22));
        }

        Path push() {
            return cap(Paths.line(square, end).constant(end), 20);
        }
    }
}
