package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import static org.firstinspires.ftc.teamcode.opmodes.autos.ThreeTipsAutoConstants.FIELD_SIZE_INCHES;

/**
 * What {@link ThreeTipsAuto} needs from a route. Written in red Pedro inches, intake forward; blue is
 * the same route rotated 180 degrees about the 141.5-inch field center. Every path that starts where
 * the robot was stopped by something takes the measured pose.
 */
abstract class TipsRoute {
    private static final PoseFactory P = PoseFactory.degrees();
    private final boolean blue;
    final ShotRpm rpm;

    TipsRoute(boolean blue, ShotRpm rpm) {
        this.blue = blue;
        this.rpm = rpm;
    }

    /** Flywheel target of each volley. It belongs to the route: it follows from the shot spots. */
    static final class ShotRpm {
        final double preload, garden, farFlower, partner, sideFlower;

        ShotRpm(double preload, double garden, double farFlower, double partner, double sideFlower) {
            this.preload = preload;
            this.garden = garden;
            this.farFlower = farFlower;
            this.partner = partner;
            this.sideFlower = sideFlower;
        }
    }

    final Pose pose(double x, double y, double degrees) {
        return blue ? P.of(FIELD_SIZE_INCHES - x, FIELD_SIZE_INCHES - y, degrees + 180) : P.of(x, y, degrees);
    }

    final Pose asRed(Pose pose) {
        return blue ? P.of(FIELD_SIZE_INCHES - pose.x(), FIELD_SIZE_INCHES - pose.y(), Math.toDegrees(pose.heading()) - 180) : pose;
    }

    static Path cap(Path path, double inchesPerSecond) {
        return path.with(Constants.foresightConfig.maxVelocityConstraint.at(inchesPerSecond));
    }

    /** The auto stops if a FLOWER is not reached, or a volley not ready, this long after driving off. */
    double flowerTimeoutSeconds() {
        return 2.6;
    }

    double shotTimeoutSeconds() {
        return 4.8;
    }

    abstract Pose start();
    abstract Path gardenPickup();
    abstract Path gardenToShot(Pose from);
    abstract Path farPickup(Pose from);
    abstract Path farExit(Pose from);
    abstract Path partnerPickup(Pose from);
    abstract Path partnerExit(Pose from);
    abstract Path sidePickup(Pose from);
    abstract Path sideExit(Pose from);

    /** True if the Garden shot spot is so close to the Far flower that the scoop needs room to come down. */
    abstract boolean backsOffBeforeFarScoop();

    // Retreat along the measured chassis rear before lowering the scoop near the Far flower post.
    final Path farScoopClearance(Pose from) {
        Pose back = new Pose(from.x() - ThreeTipsAutoConstants.FAR_SCOOP_BACKOFF_INCHES * Math.cos(from.heading()),
                from.y() - ThreeTipsAutoConstants.FAR_SCOOP_BACKOFF_INCHES * Math.sin(from.heading()), from.heading());
        return cap(Paths.line(from, back).constant(back), ThreeTipsAutoConstants.FAR_SCOOP_BACKOFF_SPEED);
    }

    /** True if {@link #park} drives to the park pose in one go, false for {@link #lineUp} then {@link #push}. */
    abstract boolean parksInOnePath();

    Path park(Pose from) {
        throw new UnsupportedOperationException("This route lines up, then pushes");
    }

    Path lineUp(Pose from) {
        throw new UnsupportedOperationException("This route parks in one path");
    }

    Path push() {
        throw new UnsupportedOperationException("This route parks in one path");
    }
}
