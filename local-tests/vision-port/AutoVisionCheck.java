package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.AutoEndPose;
import static org.firstinspires.ftc.teamcode.subsystems.vision.VisionPoseHistory.*;

public final class AutoVisionCheck {
    private final AutoVisionCorrection auto = new AutoVisionCorrection();
    private Pose od = new Pose(70.75, 70.75, 0);
    private long now = 1_000_000_000L;
    private final Alliance alliance;

    AutoVisionCheck(Alliance alliance) { this.alliance = alliance; }

    private static void check(boolean value, String message) {
        if (!value) throw new AssertionError(message);
    }

    private Vision.Observation frame(double offset) {
        return new Vision.Observation(pose(0, offset, 30), now - 40_000_000L, now / 1e9, 0);
    }

    private void tick(Vision.Observation f, boolean gate, double speed) {
        auto.correct(now, od, new Velocity(speed,0,0), 30, 0, f, alliance, null, gate, p -> od = p);
        now += 30_000_000L;
    }

    private void repeat(int times, double offset, boolean gate, double speed) {
        for (int i=0; i<times; i++) tick(frame(offset), gate, speed);
    }

    private void exercise() {
        // Frames may arrive before the turret settles, while valid odometry already exists.
        repeat(15, 2, false, 0);
        check(auto.count()==0, "early vision must leave the start pose alone");
        for (int i=0; i<5; i++) tick(null,false,0);
        for (int i=0; i<5; i++) {
            tick(new Vision.Observation(pose(0,2,30), now-250_000_000L, now/1e9,0),false,0);
            tick(new Vision.Observation(pose(0,2,48), now-40_000_000L, now/1e9,0),false,0);
        }
        check(auto.count()==0,"stale frames and excessive heading error");
        repeat(5, 12, false, 0);
        repeat(5, 2, false, 32);
        repeat(5, 2, true, 0);
        check(auto.count()==0, "dropout, outlier, high speed and firing must not change OD");
        tick(frame(2),false,0); // exposed while gate open
        Vision.Observation one = frame(2);
        for (int k=0;k<3;k++) tick(one,false,0);
        tick(frame(2),false,0);
        check(auto.count()==0, "duplicate images cannot confirm initial pose");
        tick(frame(2),false,0);
        check(auto.count()==1 && Math.abs(od.x()-72.75)<1e-6 && Math.abs(od.y()-70.75)<1e-6
                && Math.abs(od.heading())<1e-6, "three frames with turret and Pedro offsets");
        repeat(6,7,false,0);
        check(auto.count()==1,"cooldown prevents repeated corrections");
        repeat(16,2,false,0);
        check(auto.count()==1,"no repeated writes when aligned");
        repeat(2,7,false,0);
        tick(null,false,0);
        repeat(2,7,false,0);
        check(auto.count()==1,"missing frame breaks confirmation");
        tick(frame(7),false,0);
        check(auto.count()==2 && Math.abs(od.x()-77.75)<1e-6, "later drift correction");
        Pose roundTrip = AutoEndPose.toPedro(AutoEndPose.fromPedro(new Pose(54.3656,9.439,Math.toRadians(270))));
        check(Math.abs(roundTrip.x()-54.3656)<1e-6 && Math.abs(roundTrip.y()-9.439)<1e-6
                && Math.abs(wrap(Math.toDegrees(roundTrip.heading())-270))<1e-6,"round trip");
    }

    public static void main(String[] args) {
        new AutoVisionCheck(Alliance.RED).exercise();
        new AutoVisionCheck(Alliance.BLUE).exercise();
        System.out.println("Auto vision checks passed for both alliances");
    }
}
