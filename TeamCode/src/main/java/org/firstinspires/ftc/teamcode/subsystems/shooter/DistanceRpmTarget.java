package org.firstinspires.ftc.teamcode.subsystems.shooter;

/** Shapes distance-mode setpoints; measured-speed feedback and fixed-mode targets are independent. */
public final class DistanceRpmTarget {
    private double filtered, latched;

    public void reset(double rpm) { filtered=latched=rpm; }

    public double update(double requested, double seconds) {
        if (!Double.isFinite(requested) || !Double.isFinite(seconds) || seconds<=0) return latched;
        filtered+=seconds/(ShooterConstants.DISTANCE_TARGET_FILTER_SECONDS+seconds)*(requested-filtered);
        if(Math.abs(filtered-latched)>=ShooterConstants.DISTANCE_TARGET_DEADBAND_RPM) latched=filtered;
        return latched;
    }
}
