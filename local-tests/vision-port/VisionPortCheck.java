package org.firstinspires.ftc.teamcode.subsystems.vision;

import java.lang.reflect.*;
import java.util.*;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.limelightvision.*;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.teamcode.commands.*;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.Pinpoint;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import static org.firstinspires.ftc.teamcode.subsystems.vision.VisionPoseHistory.*;

public final class VisionPortCheck {
    private static int checks;
    private static double runtime;
    private static void check(boolean ok, String message) { checks++; if (!ok) throw new AssertionError(message); }
    private static void close(double actual, double expected, String message) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) < 1e-5, message + ": " + actual + " != " + expected);
    }
    private static Pose3D raw(double x, double y, double heading, double tilt) {
        double h = VisionConstants.hivePivotHeightInches, a = Math.toRadians(tilt), b = Math.toRadians(heading);
        double yaw = Math.atan2(Math.sin(b), Math.cos(a)*Math.cos(b));
        double pitch = Math.asin(Math.sin(a)*Math.cos(b));
        double roll = Math.atan2(Math.sin(a)*Math.sin(b), Math.cos(a));
        return new Pose3D(new Position(DistanceUnit.INCH, Math.cos(a)*x-Math.sin(a)*h,
                y, -Math.sin(a)*x-Math.cos(a)*h+h, 0),
                new YawPitchRollAngles(AngleUnit.RADIANS,yaw,pitch,roll,0));
    }
    private static Vision.Observation frame(double time, double x, double y, double heading) {
        return new Vision.Observation(pose(x,y,heading), (long)(time*1e9),time,0);
    }
    private static VisionPoseHistory history(Pose2D od, double turret) {
        VisionPoseHistory h = new VisionPoseHistory();
        for(int i=0;i<=70;i++)h.record(i*10_000_000L,od,turret,0);
        return h;
    }
    private static Servo servo() { return (Servo)Proxy.newProxyInstance(Servo.class.getClassLoader(), new Class<?>[]{Servo.class},(o,m,a)->null); }
    private static DcMotorEx motor() { return (DcMotorEx)Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),new Class<?>[]{DcMotorEx.class},(o,m,a)->null); }
    private static AnalogInput analog(double[] voltage) {
        AnalogInputController ctrl = (AnalogInputController)Proxy.newProxyInstance(
                AnalogInputController.class.getClassLoader(),
                new Class<?>[]{AnalogInputController.class},
                (o,m,a)->"getAnalogInputVoltage".equals(m.getName()) ? voltage[0] : "getMaxAnalogInputVoltage".equals(m.getName()) ? 3.3 : null);
        return new AnalogInput(ctrl, 0);
    }
    private static Map<String,String> data(TelemetryPacket p)throws Exception {
        Field f=TelemetryPacket.class.getDeclaredField("data"); f.setAccessible(true); return (Map<String,String>)f.get(p);
    }
    private static Pose2D thresholdCycle(Pose2D od, Pose2D visual) {
        VisionCalibration calibration=new VisionCalibration();calibration.update(0,od,null,null,0,0,false,false,Alliance.BLUE, null);
        Pose2D correction=null;
        for(int i=0;i<3;i++)correction=calibration.update(.1+i*.03,od,visual,frame(.09+i*.03,0,0,0),0,0,false,false,Alliance.BLUE, null);
        return correction;
    }
    public static void main(String[] args)throws Exception {
        for(double tilt:new double[]{-30,0,30})for(double yaw:new double[]{-179,-90,0,90,179}) {
            var solved=VisionMath.solveHiveFlatPose(raw(30,12,yaw,tilt),VisionConstants.hivePivotHeightInches,35,10);
            check(solved.correction!=null,"source solver accepts synthetic physical pose");
            close(x(solved.correction.robotPose),30,"source tilt-corrected X");close(y(solved.correction.robotPose),12,"source Y");
            close(wrap(heading(solved.correction.robotPose)-yaw),0,"source full 3D yaw");
            close(solved.correction.hiveAngleDegrees,-tilt,"source HIVE tilt convention");
        }
        check(VisionMath.solveHiveFlatPose(null,43.95,35,10).correction==null,"missing pose rejected");
        check(VisionMath.solveHiveFlatPose(raw(30,12,0,50),VisionConstants.hivePivotHeightInches,35,10).correction==null,"excess tilt rejected");
        Pose2D od=pose(72,72,15);
        for(double turret:new double[]{-150,-45,0,45,150}) {
            var h=history(od,turret);var camera=frame(.65,20,-10,15+turret);
            var chassis=h.chassisAtCapture(camera);check(chassis!=null,"turret angle history ready");
            close(x(chassis),62,"map rotation and translation X");close(y(chassis),52,"map rotation and translation Y");
            close(wrap(heading(chassis)-15),0,"camera yaw subtracts turret angle and right-facing center");
        }
        var h=history(od,0);var f=frame(.65,20,-10,0);var chassis=h.chassisAtCapture(f);
        Pose2D moved=pose(73,74,25), transported=h.transportToNow(f.captureNanos,chassis,moved);
        close(x(transported),62+Math.cos(Math.toRadians(-15))-2*Math.sin(Math.toRadians(-15)),"exposure motion compensated X");
        close(heading(transported),10,"exposure heading delta preserved");
        h.rebase(moved,transported);var again=h.transportToNow(f.captureNanos,chassis,transported);
        close(x(again),x(transported),"history rebase prevents duplicate X correction");close(heading(again),heading(transported),"history rebase prevents heading overshoot");
        var shortHistory=new VisionPoseHistory();shortHistory.record(0,od,0,0);
        check(shortHistory.chassisAtCapture(frame(0,20,-10,0))==null,"initial turret settle required");
        h=history(od,0);h.record(710_000_000L,od,40,10);
        check(h.chassisAtCapture(frame(.71,20,-10,0))==null,"fast/untracked turret frame rejected");
        h.record(2_000_000_000L,od,40,0);check(h.chassisAtCapture(f)==null,"history gap discards old exposure");

        var c = new VisionCalibration();
        Pose2D visual = pose(90, 72, 0);
        check(c.update(1.0, od, visual, frame(0.99, 0, 0, 0), 30, 20, true, false, Alliance.BLUE, null) == null,
                "shooting (RT held) strictly blocks calibration");
        check(c.update(1.1, od, visual, frame(1.09, 0, 0, 0), 30, 20, true, true, Alliance.BLUE, null) == null,
                "shooting (feeding) strictly blocks calibration");
        c.force(1.2);
        check(c.update(1.21, od, visual, frame(1.20, 0, 0, 0), 30, 20, true, true, Alliance.BLUE, null) == null,
                "manual B is strictly blocked while shooting");
        var corrected = c.update(1.5, od, visual, frame(1.49, 0, 0, 0), 30, 20, false, false, Alliance.BLUE, null);
        check(corrected == visual, "first valid non-shooting frame calibrates immediately even while moving");
        c.markApplied(1.5, 1.49);
        check(c.update(1.51, od, visual, frame(1.49, 0, 0, 0), 0, 0, false, false, Alliance.BLUE, null) == null,
                "physical frame only applied once");
        check(c.update(3.49, od, visual, frame(3.48, 0, 0, 0), 0, 0, false, false, Alliance.BLUE, null) == null,
                "periodic calibration waits until 2.0s elapsed");
        check(c.update(3.50, od, visual, frame(3.49, 0, 0, 0), 40, 25, true, false, Alliance.BLUE, null) == null,
                "periodic calibration is strictly blocked at 2.0s if shooting");
        check(c.update(3.55, od, visual, frame(3.54, 0, 0, 0), 40, 25, false, false, Alliance.BLUE, null) == visual,
                "periodic calibration triggers at/after 2.0s when not shooting");
        c.markApplied(3.55, 3.54);
        check(c.update(6.00, od, visual, frame(3.54, 0, 0, 0), 0, 0, false, false, Alliance.BLUE, null) == null,
                "same physical frame cannot be applied again even after 2.0s");
        c.force(4.0);
        check(c.update(4.05, od, visual, frame(4.04, 0, 0, 0), 99, 99, false, false, Alliance.BLUE, null) == visual,
                "manual B bypasses 2.0s periodic interval when not shooting");
        c.markApplied(4.05, 4.04);
        c.force(4.5);
        c.update(5.6, od, null, null, 0, 0, false, false, Alliance.BLUE, null);
        check(c.update(5.7, od, visual, frame(5.69, 0, 0, 0), 0, 0, false, false, Alliance.BLUE, null) == null,
                "B timeout prevents a late forced rewrite within 2.0s periodic interval");
        Pose2D center = pose(72, 72, 0);
        c = new VisionCalibration();
        c.update(0.1, pose(72, 71.99, 0), pose(72, 72.01, 0), frame(0.09, 0, 0, 0), 0, 0, false, false, Alliance.BLUE, null);
        check(c.getAimErrorDegrees() < 0.1, "CELL boundary cannot create a false aim-angle jump");

        LLResult result=new LLResult();result.pose=raw(30,12,0,0);Limelight3A camera=new Limelight3A();camera.latest=result;
        Vision v=new Vision(new HardwareMap(Map.of("limelight",camera)),Alliance.BLUE);v.periodic();check(v.getObservation()!=null,"two source-qualified tags accepted");
        long capture=v.getObservation().captureNanos;v.periodic();check(v.getObservation().captureNanos==capture,"cached result retains true capture timestamp");
        result.tags=1;v.periodic();check(v.getObservation()==null,"single botpose tag rejected");result.tags=2;
        result.fiducialCount=1;v.periodic();check(v.getObservation()==null,"single usable fiducial rejected");result.fiducialCount=2;
        result.valid=false;v.periodic();check(v.getObservation()==null,"invalid new result never falls back");result.valid=true;
        result.pipeline=1;v.periodic();check(v.getObservation()==null,"wrong pipeline rejected");result.pipeline=0;
        result.id=30;v.periodic();check(v.getObservation()==null,"opposite alliance tag rejected");result.id=38;
        result.area=0;v.periodic();check(v.getObservation()==null,"small tag rejected");result.area=.01;
        result.latency=201;v.periodic();check(v.getObservation()==null,"old exposure rejected");result.latency=30;
        result.control=0;v.periodic();check(v.getObservation()==null,"previous OpMode result rejected");result.control=System.currentTimeMillis()+10000;
        Field frozen=Vision.class.getDeclaredField("physicalSeenNanos");frozen.setAccessible(true);frozen.setLong(v,System.nanoTime()-300_000_000L);
        v.periodic();check(v.getObservation()==null,"frozen physical frame rejected");result.timestamp=2;v.periodic();check(v.getObservation()!=null,"new frame recovers after frozen one");
        v.stop();v.periodic();check(v.getObservation()==null,"stop clears vision");

        Map<String,Object> devices=new HashMap<>();devices.put("limelight",camera);devices.put("od",new GoBildaPinpointDriver());
        for(String n:new String[]{"s0","s00","s1","s2","s01"})devices.put(n,servo());devices.put("03",motor());devices.put("02",motor());
        HardwareMap hw=new HardwareMap(devices);Pinpoint pinpoint=new Pinpoint(hw,od);pinpoint.periodic();pinpoint.periodic();Turret turret=new Turret(hw);
        // Exercise both sides of the selector, including Y exactly on the centerline.
        for(boolean blue:new boolean[]{false,true}) {
            double robotX=blue?124:20, yaw=blue?-90:90;
            for(double robotY:new double[]{46,71.99,72,98}) {
                Pose2D robot=pose(robotX,robotY,yaw);
                TurretAimCommand aim=new TurretAimCommand(()->robot,blue ? Alliance.BLUE : Alliance.RED,()->null,turret);
                aim.execute();
                double tx = blue ? 84.758359 : 59.258359;
                double dx = tx - robotX, dy = (robotY < 72 ? 55.549671 : 88.450329) - robotY;
                close(aim.getTargetDistanceCm(),Math.hypot(dx,dy)*2.54,"new Hive range");
                close(turret.getOffsetDegrees(),wrap(Math.toDegrees(Math.atan2(dy,dx))-yaw+90),"new Hive bearing");
            }
        }
        // Drive both alliance selection paths from physical MT1 poses and check loss across midfield.
        for (Alliance alliance : Alliance.values()) {
            boolean blue = alliance == Alliance.BLUE;
            LLResult hiveResult = new LLResult();
            hiveResult.pipeline = blue ? 0 : 1;
            hiveResult.id = blue ? 38 : 34;
            hiveResult.latency = 0;
            Limelight3A hiveCamera = new Limelight3A();
            hiveCamera.latest = hiveResult;
            Vision hiveVision = new Vision(new HardwareMap(Map.of("limelight", hiveCamera)), alliance);
            Pose2D[] robot = {pose(72, 95, 0)};
            TurretAimCommand aim = new TurretAimCommand(() -> robot[0], alliance,
                    hiveVision::getLastRaisedCell, turret);
            CellCluster audience = blue ? CellCluster.BLUE_AUDIENCE : CellCluster.RED_AUDIENCE;
            CellCluster scoring = blue ? CellCluster.BLUE_OPPOSITE_AUDIENCE : CellCluster.RED_OPPOSITE_AUDIENCE;

            aim.execute();
            check(aim.getTargetCell() == scoring, "initial no-vision target uses robot side");
            robot[0] = pose(72, 42, 0);
            aim.execute();
            check(aim.getTargetCell() == scoring, "initial side holds until vision qualifies");

            hiveResult.pose = raw(30, 12, 0, 30);
            hiveVision.periodic();
            aim.execute();
            check(aim.getTargetCell() == audience, "negative HIVE angle raises audience side on " + alliance);

            hiveResult.valid = false;
            hiveVision.periodic();
            robot[0] = pose(72, 42, 0);
            aim.execute();
            robot[0] = pose(72, 95, 0);
            aim.execute();
            check(hiveVision.getObservation() == null && aim.getTargetCell() == audience,
                    "lost tags keep last raised side across midfield on " + alliance);

            hiveResult.valid = true;
            hiveResult.timestamp++;
            hiveResult.pose = raw(30, 12, 0, -2);
            hiveVision.periodic();
            aim.execute();
            check(hiveVision.getObservation() != null && aim.getTargetCell() == audience,
                    "near-horizontal HIVE holds last target during the flip");

            hiveResult.timestamp++;
            hiveResult.pose = raw(30, 12, 0, -30);
            hiveVision.periodic();
            aim.execute();
            check(aim.getTargetCell() == scoring, "positive HIVE angle raises scoring side on " + alliance);
            close(aim.getTargetDistanceCm(), 2.54 * Math.hypot(
                    (blue ? 84.758359 : 59.258359) - 72, 88.450329 - 95), "flipped target distance");
            hiveVision.stop();
        }
        turret.setOffsetDegrees(0);
        v=new Vision(hw,Alliance.BLUE);result.timestamp=3;result.valid=false;final int[] callbacks={0};List<TelemetryPacket>packets=new ArrayList<>();
        Gamepad gp=new Gamepad();
        Intake intake=new Intake(hw);Gate gate=new Gate(hw);FeedCommand feed=new FeedCommand(intake,gate,gp,()->runtime,()->false);
        VisionUpdateCommand command=new VisionUpdateCommand(v,pinpoint,turret,()->callbacks[0]++,()->gp.right_trigger>.05,feed::isFeedingShot,packets::add);
        Field histField=VisionUpdateCommand.class.getDeclaredField("history");histField.setAccessible(true);VisionPoseHistory hist=(VisionPoseHistory)histField.get(command);
        long now=System.nanoTime();for(int i=0;i<80;i++)hist.record(now-850_000_000L+i*10_000_000L,od,0,0);
        feed.initialize();
        gp.right_trigger=1;
        runtime=0;
        feed.execute();
        check(gate.isOpen() && !feed.isFeedingShot(), "RT immediately opens gate before actual feeding");
        result.valid=true;
        result.timestamp=4;
        v.periodic();
        command.execute();
        check(pinpoint.getRewriteCount()==0, "no automatic rewrite during mechanical gate opening");
        result.valid=false;
        runtime=.101;
        feed.execute();
        close(intake.getFeedPower(),.75,"firing starts without vision");
        check(feed.isFeedingShot(), "shot correction is armed during actual feeding");
        v.periodic();
        command.execute();
        check(pinpoint.getRewriteCount()==0,"no invalid camera rewrite");
        Map<String,String>d=data(packets.get(packets.size()-1));
        // During feeding, even a valid frame does not rewrite Pinpoint.
        result.valid=true;
        result.latency=0;
        result.timestamp=5;
        v.periodic();
        command.execute();
        check(pinpoint.getRewriteCount()==0 && callbacks[0]==0, "no automatic rewrite while actively feeding shot");
        // Releasing RT ends the shot and immediately rewrites Pinpoint once using the latest usable frame.
        gp.right_trigger=0;
        runtime=.3;
        feed.execute();
        check(!feed.isFeedingShot(), "releasing RT clears shot feeding status");
        v.periodic();
        command.execute();
        check(pinpoint.getRewriteCount()==1 && callbacks[0]==1, "ending RT feeding immediately rewrites Pinpoint once and flashes blue");
        close(x(pinpoint.getPose()),84,"real device mapped X");
        close(y(pinpoint.getPose()),42,"real device mapped Y");
        close(heading(pinpoint.getPose()),0,"real device chassis heading");
        result.timestamp=6;
        v.periodic();
        command.execute();
        check(pinpoint.getRewriteCount()==1,"later frames cannot repeat the post-shot rewrite");
        // Manual B is also strictly blocked while RT is held.
        gp.right_trigger=1;
        runtime=.4;
        feed.execute();
        command.forceVisionAlignment();
        command.execute();
        check(pinpoint.getRewriteCount()==1 && callbacks[0]==1, "manual B is strictly blocked while shooting");
        // Releasing RT allows the pending manual B calibration to apply on a valid frame.
        gp.right_trigger=0;
        runtime=.5;
        feed.execute();
        result.valid=true;
        result.timestamp=7;
        v.periodic();
        command.execute();
        check(pinpoint.getRewriteCount()==2 && callbacks[0]==2,
                "releasing RT allows pending manual B calibration to apply");
        result.valid=false;
        v.periodic();
        Field dashboard=VisionUpdateCommand.class.getDeclaredField("nextDashboard");
        dashboard.setAccessible(true);
        dashboard.setDouble(command, 0);
        command.execute();
        d=data(packets.get(packets.size()-1));
        close(Double.parseDouble(d.get("LL_valid")),0,"Dashboard invalid flag");
        close(Double.parseDouble(d.get("OD_minus_LL_X_cm")),0,"invalid Dashboard X zero");
        result.valid=false;v.periodic();command.execute();check(command.getAimPose()==pinpoint.getPose(),"lost Tag aiming continues from Pinpoint");

        // Verify analog turret feedback voltage mapping and VisionUpdateCommand usage.
        close(Turret.analogVoltageToOffsetDegrees(3.04), 160.0, "analog 3.04V maps to servo pos 0 (+160 deg)");
        close(Turret.analogVoltageToOffsetDegrees(0.10), -160.0, "analog 0.10V maps to servo pos 1 (-160 deg)");
        close(Turret.analogVoltageToOffsetDegrees(1.57), 0.0, "analog 1.57V maps to servo center (0 deg)");
        close(Turret.analogVoltageToOffsetDegrees(2.305), 80.0, "analog 2.305V maps to servo pos 0.25 (+80 deg)");
        int[] servoMoves = {0};
        Servo countingServo = (Servo)Proxy.newProxyInstance(Servo.class.getClassLoader(), new Class<?>[]{Servo.class},
                (o, m, a) -> { if ("setPosition".equals(m.getName())) servoMoves[0]++; return null; });
        devices.put(TurretConstants.FIRST_SERVO_NAME, countingServo);
        devices.put(TurretConstants.SECOND_SERVO_NAME, countingServo);
        double[] analogVoltage = {2.305};
        devices.put(TurretConstants.ANALOG_INPUT_NAME, analog(analogVoltage));
        Turret analogTurret = new Turret(hw);
        check(servoMoves[0] == 0, "turret initialization does not move turret servos");
        analogTurret.setOffsetDegrees(-60); // Commanded differs by 140 deg from actual analog angle (+80 deg).
        check(analogTurret.hasAnalogFeedback(), "turret detects configured analog input");
        close(analogTurret.getMeasuredOffsetDegrees(10.0), 80.0, "measured offset uses analog voltage, not commanded servo angle");
        Pinpoint analogPinpoint = new Pinpoint(hw, od);
        analogPinpoint.periodic(); analogPinpoint.periodic();
        Vision analogVision = new Vision(hw, Alliance.BLUE);
        VisionUpdateCommand analogCmd = new VisionUpdateCommand(analogVision, analogPinpoint, analogTurret,
                ()->{}, ()->false, ()->false, packets::add);
        Field analogHistField = VisionUpdateCommand.class.getDeclaredField("history");
        analogHistField.setAccessible(true);
        VisionPoseHistory analogHist = (VisionPoseHistory)analogHistField.get(analogCmd);
        long analogNow = System.nanoTime();
        for (int i = 0; i < 80; i++) analogHist.record(analogNow - 850_000_000L + i * 10_000_000L, od, 80.0, 0.0);
        result.valid = true;
        result.latency = 0;
        result.timestamp = 8;
        analogVision.periodic();
        analogCmd.forceVisionAlignment();
        analogCmd.execute();
        check(analogPinpoint.getRewriteCount() == 1, "analog feedback calibrates even when commanded turret differs");
        // map heading = 0, mapToPinpointYaw = -90, centerCameraYaw = -90, analog turret = +80 => chassis heading = -80 deg.
        close(heading(analogPinpoint.getPose()), -80.0, "chassis heading uses analog turret angle (+80 deg)");
        System.out.println("Passed "+checks+" vision-port checks: source geometry, turret/frame conversion, analog feedback, timestamps, calibration gates, independent threshold boundaries, one rewrite per shot, manual B hardware writes, dropout and Dashboard.");
    }
}
