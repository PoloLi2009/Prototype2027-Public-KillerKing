package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import java.util.function.Function;

public final class RouteMirrorCheck {
    static int checks;
    static void near(double a,double b,String message) { checks++; if(!Double.isFinite(a)||Math.abs(a-b)>1e-6)throw new AssertionError(message+": "+a+" != "+b); }
    static void pose(Pose actual,Pose expected,String name) {
        near(actual.x(),expected.x(),name+" X"); near(actual.y(),expected.y(),name+" Y");
        near(Math.IEEEremainder(actual.heading()-expected.heading(),2*Math.PI),0,name+" heading");
    }
    static Pose mirror(Pose pose) { return new Pose(141.5-pose.x(),141.5-pose.y(),pose.heading()+Math.PI); }
    static void paths(Path red,Path blue,Path reference,String name) {
        near(red.curve.length(),reference.curve.length(),name+" keeps original red length");
        near(blue.curve.length(),red.curve.length(),name+" mirror length");
        for(int i=0;i<=60;i++) {
            double t=i/60.; pose(red.get(t),reference.get(t),name+" red reference "+i);
            pose(blue.get(t),mirror(red.get(t)),name+" blue mirror "+i);
        }
    }
    static void dynamic(String name,AutoRoute.ThreeTips red,AutoRoute.ThreeTips blue,ReferenceRedRoute ref,
                        Function<Pose,Path> redPath,Function<Pose,Path> bluePath,Function<Pose,Path> original,Pose start) {
        paths(redPath.apply(start),bluePath.apply(mirror(start)),original.apply(start),name);
        Pose measured=new Pose(start.x()+.37,start.y()-.51,start.heading()+.03);
        paths(redPath.apply(measured),bluePath.apply(mirror(measured)),original.apply(measured),name+" measured start");
    }
    static void twoTipsAndParking() {
        AutoRoute.TwoTips red = new AutoRoute.TwoTips(false), blue = new AutoRoute.TwoTips(true);
        Path[] r = {red.gardenPickup(), red.gardenToShot(), red.farPickup(), red.farExit(),
                red.sidePickup(), red.sideExit(), red.park()};
        Path[] b = {blue.gardenPickup(), blue.gardenToShot(), blue.farPickup(), blue.farExit(),
                blue.sidePickup(), blue.sideExit(), blue.park()};
        Pose[] ends = {red.garden, red.gardenShot, red.farFlower, red.farShot, red.sideFlower, red.sideShot, red.end};
        double[][] original = {{6.9632,9.9654,270}, {55.4026,123.3594,270}, {46.5317,134.4926,90},
                {36.9136,123.0785,90}, {9.608,46.9503,180}, {49.0151,122.846,160}, {11.9513,94.5223,.1336}};
        pose(red.start, new Pose(54.3656,9.439,Math.toRadians(270)), "two-tip start");
        for (int i=0; i<r.length; i++) {
            double[] p = original[i];
            pose(ends[i], new Pose(p[0],p[1],Math.toRadians(p[2])), "two-tip waypoint "+i);
            near(r[i].endPose().x(),p[0],"endpoint X");
            near(r[i].endPose().y(),p[1],"endpoint Y");
            for (int k=0; k<=60; k++) pose(b[i].get(k/60.), mirror(r[i].get(k/60.)), "two-tip mirror "+i);
        }
        AutoRoute.ParkOnly rp = new AutoRoute.ParkOnly(false), bp = new AutoRoute.ParkOnly(true);
        pose(rp.start, new Pose(9.7407,134.4633,Math.PI/2), "red park start");
        pose(bp.start, new Pose(131.7593,7.0367,3*Math.PI/2), "blue park start");
        pose(rp.park().endPose(), new Pose(9.8867,114.8551,0), "red park end");
        pose(bp.park().endPose(), new Pose(131.6133,26.6449,Math.PI), "blue park end");
    }

    public static void main(String[] args) {
        twoTipsAndParking();
        AutoRoute.ThreeTips red=new AutoRoute.ThreeTips(false),blue=new AutoRoute.ThreeTips(true);ReferenceRedRoute ref=new ReferenceRedRoute();
        Pose[] r={red.start,red.garden,red.gardenShot,red.farFlower,red.farShot,red.partner,red.partnerShot,red.sideFlower,red.sideShot,red.square,red.end};
        Pose[] b={blue.start,blue.garden,blue.gardenShot,blue.farFlower,blue.farShot,blue.partner,blue.partnerShot,blue.sideFlower,blue.sideShot,blue.square,blue.end};
        for(int i=0;i<r.length;i++){pose(b[i],mirror(r[i]),"waypoint "+i);pose(blue.asRed(b[i]),r[i],"canonical thresholds "+i);}
        paths(red.gardenPickup(),blue.gardenPickup(),ref.gardenPickup(),"Garden");
        dynamic("Garden shot",red,blue,ref,red::gardenToShot,blue::gardenToShot,ref::gardenToShot,red.garden);
        dynamic("Far pickup",red,blue,ref,red::farPickup,blue::farPickup,ref::farPickup,red.gardenShot);
        dynamic("Far exit",red,blue,ref,red::farExit,blue::farExit,ref::farExit,red.farFlower);
        dynamic("Partner pickup",red,blue,ref,red::partnerPickup,blue::partnerPickup,ref::partnerPickup,red.farShot);
        dynamic("Partner exit",red,blue,ref,red::partnerExit,blue::partnerExit,ref::partnerExit,red.partner);
        dynamic("Side pickup",red,blue,ref,red::sidePickup,blue::sidePickup,ref::sidePickup,red.partnerShot);
        dynamic("Side exit",red,blue,ref,red::sideExit,blue::sideExit,ref::sideExit,red.sideFlower);
        dynamic("Line up",red,blue,ref,red::lineUp,blue::lineUp,ref::lineUp,red.sideShot);
        paths(red.push(),blue.push(),ref.push(),"Push");
        for (double heading : new double[]{0, Math.PI/2, Math.PI, 3*Math.PI/2, .73}) {
            Pose measured = new Pose(46.5, 121.8, heading);
            Path retreat = red.farScoopClearance(measured), blueRetreat = blue.farScoopClearance(mirror(measured));
            Pose end = retreat.endPose();
            near(Math.hypot(end.x()-measured.x(),end.y()-measured.y()),10/2.54,"clearance is ten cm");
            near((end.x()-measured.x())*Math.cos(heading)+(end.y()-measured.y())*Math.sin(heading),-10/2.54,"clearance follows chassis rear");
            pose(blueRetreat.endPose(),mirror(end),"blue clearance mirrored");
            for(int i=0;i<=20;i++)pose(blueRetreat.get(i/20.),mirror(retreat.get(i/20.)),"retreat path symmetry");
        }
        Path redRetreat = red.farScoopClearance(red.gardenShot), blueRetreat = blue.farScoopClearance(blue.gardenShot);
        if (!(redRetreat.endPose().y()<red.gardenShot.y() && blueRetreat.endPose().y()>blue.gardenShot.y()))
            throw new AssertionError("Far flower clearance must move away from the post for both alliances");
        near(blue.start.x(),87.1344,"blue start X");near(blue.start.y(),132.061,"blue start Y");
        near(blue.end.x(),133.5,"blue end X");near(blue.end.y(),53,"blue end Y");
        System.out.println("Passed "+checks+" route checks: original red preserved, all blue positions/headings mirrored, measured-pose exits, ten-cm pre-scoop retreat and parking.");
    }
}
