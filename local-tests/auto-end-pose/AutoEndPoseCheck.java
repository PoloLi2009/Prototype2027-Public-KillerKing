import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.AutoEndPose;
import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;

import java.lang.reflect.Field;
import java.util.concurrent.TimeUnit;

public final class AutoEndPoseCheck {
    public static void main(String[] args) throws Exception {
        for (Alliance alliance : Alliance.values()) {
            for (String route : new String[]{"2Tips", "3Tips", "ParkOnly"}) {
                String auto = (alliance == Alliance.RED ? "Red" : "Blue") + route;
                AutoEndPose.Run run = AutoEndPose.begin(alliance, auto);
                run.observe(new Pose(10, 14, 0.1), DeviceStatus.READY);
                run.observe(new Pose(14, 23, Math.PI / 2), DeviceStatus.READY);
                run.finish();
                AutoEndPose.Result result = AutoEndPose.consume(alliance);
                check(result.source.equals(auto), "wrong source");
                check(result.pose != null, "missing final sample");
                near(result.pose.getX(DistanceUnit.INCH), 15.25);
                near(result.pose.getY(DistanceUnit.INCH), 24.25);
                near(result.pose.getHeading(AngleUnit.DEGREES), 90);
                check(AutoEndPose.consume(alliance).pose == null, "handoff replayed");
            }
        }

        AutoEndPose.Run wrongAlliance = measured("red");
        wrongAlliance.finish();
        check(AutoEndPose.consume(Alliance.BLUE).pose == null, "wrong alliance accepted");
        check(AutoEndPose.consume(Alliance.RED).pose == null, "rejected pose was not cleared");

        AutoEndPose.Run previous = measured("previous");
        previous.finish();
        AutoEndPose.begin(Alliance.RED, "new Auto canceled in INIT").finish();
        check(AutoEndPose.consume(Alliance.RED).pose == null, "previous match pose leaked");

        AutoEndPose.Run invalid = AutoEndPose.begin(Alliance.RED, "invalid");
        invalid.observe(new Pose(1, 2, 0), DeviceStatus.CALIBRATING);
        invalid.observe(new Pose(Double.NaN, 2, 0), DeviceStatus.READY);
        invalid.finish();
        check(AutoEndPose.consume(Alliance.RED).pose == null, "invalid sample accepted");

        AutoEndPose.Run staleSample = measured("stale sample");
        backdate(staleSample, "lastSampleAtNs", 1000);
        staleSample.finish();
        check(AutoEndPose.consume(Alliance.RED).pose == null, "old Auto sample accepted");

        AutoEndPose.Run expired = measured("expired handoff");
        expired.finish();
        backdate(expired, "finishedAtNs", 121000);
        check(AutoEndPose.consume(Alliance.RED).pose == null, "expired handoff accepted");

        System.out.println("AutoEndPose: both alliances/routes, coordinate transform, one-time consume, wrong alliance, canceled INIT, invalid and stale samples passed.");
    }

    private static AutoEndPose.Run measured(String source) {
        AutoEndPose.Run run = AutoEndPose.begin(Alliance.RED, source);
        run.observe(new Pose(1, 2, 0), DeviceStatus.READY);
        return run;
    }

    private static void backdate(AutoEndPose.Run run, String name, long milliseconds) throws Exception {
        Field field = run.getClass().getDeclaredField(name);
        field.setAccessible(true);
        field.setLong(run, System.nanoTime() - TimeUnit.MILLISECONDS.toNanos(milliseconds));
    }

    private static void near(double got, double expected) {
        check(Math.abs(got - expected) < 1e-7, "expected " + expected + ", got " + got);
    }

    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }
}
