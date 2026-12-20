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
    private static Map<String,String> data(TelemetryPacket p)throws Exception {
        Field f=TelemetryPacket.class.getDeclaredField("data"); f.setAccessible(true); return (Map<String,String>)f.get(p);
    }
    private static Pose2D thresholdCycle(Pose2D od, Pose2D visual) {
        VisionCalibration calibration=new VisionCalibration();calibration.update(0,od,null,null,0,0,false,false,true);
        Pose2D correction=null;
        for(int i=0;i<3;i++)correction=calibration.update(.1+i*.03,od,visual,frame(.09+i*.03,0,0,0),0,0,false,false,true);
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

        var c=new VisionCalibration();Pose2D visual=pose(90,72,0);
        c.update(.50,od,null,null,0,0,false,false,true);
        check(c.update(.60,od,visual,frame(.59,0,0,0),0,0,false,false,true)==null,"auto requires frame one");
        check(c.update(.61,od,visual,frame(.59,0,0,0),0,0,false,false,true)==null,"same camera frame not counted twice");
        check(c.update(.63,od,visual,frame(.62,0,0,0),0,0,false,false,true)==null,"auto requires frame two");
        var corrected=c.update(.66,od,visual,frame(.65,0,0,0),0,0,false,false,true);
        check(corrected!=null,"three distinct stable deltas correct odometry");close(x(corrected),90,"mean correction X");close(heading(corrected),0,"mean correction heading");
        c.markApplied(.66,.65);
        check(c.update(.67,od,visual,frame(.65,0,0,0),0,0,false,false,true)==null,"physical frame only applied once");
        c=new VisionCalibration();
        for(int i=0;i<8;i++)check(c.update(1+i*.1,od,visual,frame(.99+i*.1,0,0,0),0,0,true,false,true)==null,
                "RT without active shot feeding does not trigger correction");
        c.force(3);check(c.update(3.01,od,visual,frame(3,0,0,0),99,99,true,false,true)!=null,"B bypasses low-speed three-frame gate");
        c=new VisionCalibration();c.force(3);c.update(4.1,od,null,null,0,0,true,false,true);
        check(c.update(4.2,od,visual,frame(4.19,0,0,0),0,0,true,false,true)==null,"B timeout prevents a late forced rewrite");
        c=new VisionCalibration();c.update(0,od,null,null,0,0,false,false,true);
        for(int i=0;i<7;i++)check(c.update(.1+i*.03,od,visual,frame(.09+i*.03,0,0,0),11,0,false,false,true)==null,"high speed cannot automatic-correct");
        c=new VisionCalibration();c.update(0,od,null,null,0,0,false,false,true);
        for(int i=0;i<7;i++)check(c.update(.1+i*.03,od,pose(90+i*2,72,0),frame(.09+i*.03,0,0,0),0,0,false,false,true)==null,"inconsistent three-frame correction rejected");

        c = new VisionCalibration();
        check(c.update(5, od, visual, frame(4.99, 0, 0, 0), 20, 15, true, false, true) == null,
                "RT pre-open does not calibrate");
        check(c.update(5.01, od, visual, frame(5.00, 0, 0, 0), 20, 15, false, false, true) == null,
                "releasing RT before actual feeding does not trigger post-shot calibration");
        check(c.update(5.10, od, visual, frame(5.09, 0, 0, 0), 20, 15, true, true, true) == null,
                "active shot feeding does not rewrite during shooting");
        check(c.update(5.12, od, visual, frame(5.11, 0, 0, 0), 20, 15, false, false, true) == visual,
                "releasing RT after feeding immediately corrects full pose even while moving");
        c.markApplied(5.12, 5.11);
        check(c.update(5.15, od, visual, frame(5.14, 0, 0, 0), 20, 15, false, false, true) == null,
                "each shot end allows only one automatic post-shot rewrite");
        c.update(5.20, od, null, null, 20, 15, true, true, true);
        check(c.update(5.22, od, null, null, 20, 15, false, false, true) == null,
                "post-shot waits when no frame is ready at release");
        check(c.update(5.25, od, visual, frame(5.24, 0, 0, 0), 20, 15, false, false, true) == visual,
                "a new volley can post-shot correct even within the idle cooldown");
        c.markApplied(5.25, 5.24);
        c.update(5.30, od, null, null, 20, 15, true, true, true);
        c.update(5.32, od, null, null, 20, 15, false, false, true);
        c.update(6.40, od, null, null, 20, 15, false, false, true);
        check(c.update(6.42, od, visual, frame(6.41, 0, 0, 0), 20, 15, false, false, true) == null,
                "post-shot calibration times out after 1s without a usable frame");
        c.update(7.00, od, null, null, 20, 15, true, true, true);
        c.update(7.02, od, null, null, 20, 15, false, false, true);
        c.update(7.05, od, null, null, 20, 15, true, false, true);
        check(c.update(7.07, od, visual, frame(7.06, 0, 0, 0), 20, 15, false, false, true) == null,
                "starting a new RT press cancels an unfulfilled post-shot calibration");

        // Exercise each independent source threshold, including exact boundaries.
        Pose2D center=pose(72,72,0);
        // Move along the sight line so this tests only the position threshold.
        double tx=TurretConstants.BLUE_TARGET_X_INCHES, ty=TurretConstants.HIGH_TARGET_Y_INCHES;
        double ray=Math.atan2(ty-72,tx-72);
        double tenCm=10/2.54;
        check(thresholdCycle(center,pose(72+tenCm*Math.cos(ray),72+tenCm*Math.sin(ray),0))==null,"position exactly 10cm does not trigger");
        check(thresholdCycle(center,pose(72+(tenCm+.01)*Math.cos(ray),72+(tenCm+.01)*Math.sin(ray),0))!=null,"position-only error over 10cm triggers");
        check(thresholdCycle(center,pose(72,72,-2))==null,"aim exactly 2 degrees does not trigger");
        check(thresholdCycle(center,pose(72,72,-2.01))!=null,"aim-only error over 2 degrees triggers below 15-degree heading gate");
        Pose2D nearTarget=pose(tx-1,ty-1,0);
        double r=Math.sqrt(2),angle=Math.toRadians(45+15);
        Pose2D headingBoundary=pose(tx-r*Math.cos(angle),ty-r*Math.sin(angle),15);
        check(thresholdCycle(nearTarget,headingBoundary)==null,"heading exactly 15 degrees with matching aim does not trigger");
        angle=Math.toRadians(45+15.01);
        Pose2D headingOnly=pose(tx-r*Math.cos(angle),ty-r*Math.sin(angle),15.01);
        check(thresholdCycle(nearTarget,headingOnly)!=null,"heading-only error over 15 degrees triggers with matching aim and under 10cm");
        c=new VisionCalibration();c.update(0,center,null,null,0,0,false,false,true);
        for(int i=0;i<3;i++)check(c.update(.1+i*.03,pose(72,71.99,0),pose(72,72.01,0),frame(.09+i*.03,0,0,0),0,0,false,false,true)==null,
                "poses across half-field boundary compare against the same CELL");
        check(c.getAimErrorDegrees()<.1,"CELL boundary cannot create a false aim-angle jump");
        c=new VisionCalibration();c.update(0,center,null,null,0,0,false,false,true);
        check(c.update(.10,center,pose(72,72,179),frame(.09,0,0,0),0,0,false,false,true)==null,"wrapped heading sample one");
        check(c.update(.13,center,pose(72,72,180),frame(.12,0,0,0),0,0,false,false,true)==null,"wrapped heading sample two");
        corrected=c.update(.16,center,pose(72,72,-179),frame(.15,0,0,0),0,0,false,false,true);
        check(corrected!=null,"stable headings around +/-180 degrees confirm");close(wrap(heading(corrected)-180),0,"circular mean avoids erroneous zero heading");
        c=new VisionCalibration();c.force(0);
        check(c.update(.01,center,pose(72.01,72,0),frame(.009,0,0,0),99,99,true,false,true)!=null,
                "manual B can correct a sub-threshold error while firing and moving");
        c.markApplied(.01,.009);
        c.update(.02,center,null,null,0,0,false,false,true);
        check(c.update(.10,center,visual,frame(.09,0,0,0),0,0,false,false,true)==null,"cooldown confirmation one");
        check(c.update(.13,center,visual,frame(.12,0,0,0),0,0,false,false,true)==null,"cooldown confirmation two");
        check(c.update(.16,center,visual,frame(.15,0,0,0),0,0,false,false,true)==null,"three stable frames cannot bypass 300ms cooldown");
        check(c.update(.30,center,visual,frame(.29,0,0,0),0,0,false,false,true)==null,"still cooling down before 300ms");
        check(c.update(.32,center,visual,frame(.31,0,0,0),0,0,false,false,true)!=null,"confirmed automatic correction resumes after cooldown");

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
                TurretAimCommand aim=new TurretAimCommand(()->robot,()->blue,turret);
                aim.execute();
                double dx=(blue?84:60)-robotX, dy=(robotY<72?57:87)-robotY;
                close(aim.getTargetDistanceCm(),Math.hypot(dx,dy)*2.54,"new Hive range");
                close(turret.getOffsetDegrees(),wrap(Math.toDegrees(Math.atan2(dy,dx))-yaw+90),"new Hive bearing");
            }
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
        gp.right_trigger=1;
        runtime=.4;
        feed.execute();
        command.forceVisionAlignment();
        command.execute();
        check(pinpoint.getRewriteCount()==2 && callbacks[0]==2, "manual B still works during shooting");
        result.valid=false;
        v.periodic();
        command.forceVisionAlignment();
        command.execute();
        gp.right_trigger=0;
        runtime=.5;
        feed.execute();
        result.valid=true;
        result.timestamp=7;
        v.periodic();
        command.execute();
        check(pinpoint.getRewriteCount()==3 && callbacks[0]==3,
                "releasing RT does not cancel a separately requested manual B calibration");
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
        System.out.println("Passed "+checks+" vision-port checks: source geometry, turret/frame conversion, timestamps, calibration gates, independent threshold boundaries, one rewrite per shot, manual B hardware writes, dropout and Dashboard.");
    }
}
