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
        Pose[] r={red.start,red.garden,red.gardenShot,red.farFlower,red.farShot,red.partner,red.partnerShot,red.sideFlower,red.sideShot,red.end};
        Pose[] b={blue.start,blue.garden,blue.gardenShot,blue.farFlower,blue.farShot,blue.partner,blue.partnerShot,blue.sideFlower,blue.sideShot,blue.end};
        for(int i=0;i<r.length;i++){pose(b[i],mirror(r[i]),"waypoint "+i);pose(blue.asRed(b[i]),r[i],"canonical thresholds "+i);}
        Path gardenPath = red.gardenPickup(), blueGardenPath = blue.gardenPickup();
        pose(gardenPath.get(0), red.start, "Garden unchanged start");
        pose(gardenPath.endPose(), red.garden, "Garden unchanged pickup");
        double oldPeak=0, newPeak=0;
        for(int i=0;i<=200;i++) {
            double t=i/200.;
            Pose point=gardenPath.get(t);
            pose(blueGardenPath.get(t),mirror(point),"Garden wide arc mirror");
            near(Math.IEEEremainder(point.heading()-red.garden.heading(),2*Math.PI),0,"Garden keeps intake heading");
            if(point.x()<red.garden.x()-1e-6 || point.x()>red.start.x()+1e-6)
                throw new AssertionError("Garden arc leaves lateral bounds");
            oldPeak=Math.max(oldPeak,ref.gardenPickup().get(t).y());
            newPeak=Math.max(newPeak,point.y());
        }
        if(newPeak<oldPeak+6 || gardenPath.curve.length()>85)
            throw new AssertionError("Garden arc must rise at least six inches without excessive detour");
        for(double t:new double[]{.95,.97,.99,1}) {
            near(gardenPath.get(t).x(),red.garden.x(),"Garden final approach stays straight");
        }
        if(gardenPath.get(.99).y()<=gardenPath.get(1).y())
            throw new AssertionError("Garden final approach must drive intake-first toward pickup");
        dynamic("Garden shot",red,blue,ref,red::gardenToShot,blue::gardenToShot,ref::gardenToShot,red.garden);
        dynamic("Far pickup",red,blue,ref,red::farPickup,blue::farPickup,ref::farPickup,red.gardenShot);
        dynamic("Far exit",red,blue,ref,red::farExit,blue::farExit,ref::farExit,red.farFlower);
        dynamic("Partner pickup",red,blue,ref,red::partnerPickup,blue::partnerPickup,ref::partnerPickup,red.farShot);
        dynamic("Partner exit",red,blue,ref,red::partnerExit,blue::partnerExit,ref::partnerExit,red.partner);
        dynamic("Side pickup",red,blue,ref,red::sidePickup,blue::sidePickup,ref::sidePickup,red.partnerShot);
        dynamic("Side exit",red,blue,ref,red::sideExit,blue::sideExit,ref::sideExit,red.sideFlower);
        AutoRoute.TwoTips twoRed = new AutoRoute.TwoTips(false), twoBlue = new AutoRoute.TwoTips(true);
        pose(red.end, twoRed.end, "three-tip direct parking endpoint matches two-tip");
        pose(blue.end, twoBlue.end, "blue direct parking endpoint matches two-tip");
        for (Pose from : new Pose[]{red.sideShot, new Pose(red.sideShot.x()+.37,red.sideShot.y()-.51,red.sideShot.heading()+.03)}) {
            Path park = red.park(from), bluePark = blue.park(mirror(from));
            pose(park.get(0), from, "direct park measured start");
            pose(park.endPose(), twoRed.end, "direct park endpoint");
            for (int i=0;i<=60;i++) {
                Pose point=park.get(i/60.);
                pose(bluePark.get(i/60.),mirror(point),"direct park mirror");
                if(point.x()<twoRed.end.x()-1e-6 || point.y()<from.y()-1e-6 || point.y()>94.579)
                    throw new AssertionError("direct park leaves open corridor");
            }
        }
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
        near(blue.end.x(),129.5487,"blue end X");near(blue.end.y(),46.9777,"blue end Y");
        System.out.println("Passed "+checks+" route checks: Garden widened with straight intake approach, remaining scoring routes preserved, direct park matches two-tip endpoint, all blue positions/headings mirrored, measured-pose exits, ten-cm pre-scoop retreat and parking.");
    }
}
