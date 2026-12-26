package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.shooter.*;
import java.lang.reflect.Proxy;
import java.util.*;
import static org.firstinspires.ftc.teamcode.tests.ShooterTuningCheck.*;

/** Exercise the real Shooter and DS comparison against a mock encoder, without connecting to a robot. */
public final class ShooterComparisonCheck {
    private final Motor encoder = new Motor(), follower = new Motor();
    private final Shooter shooter = new Shooter(new HardwareMap(Map.of("00", encoder.proxy(), "01", follower.proxy())));
    private final ShooterComparison comparison = new ShooterComparison();
    private double now;

    private void tick(double rpm, boolean feeding) {
        encoder.rpm = rpm;
        now += .03;
        shooter.updateControl(now, 134.8);
        comparison.update(feeding, shooter);
        close(encoder.power, -follower.power, "paired flywheel outputs");
    }

    private String shown(String name) {
        String[] value = {""};
        Telemetry screen = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class}, (o, method, a) -> {
                    if (method.getName().equals("addData") && name.equals(a[0])) {
                        value[0] = a.length == 3 ? String.format(Locale.US, (String) a[1], (Object[]) a[2])
                                : String.valueOf(a[1]);
                    }
                    return null;
                });
        comparison.addTelemetry(screen);
        shooter.addTelemetry(screen);
        return value[0];
    }

    private boolean feeding;

    private void fourBallCheck() {
        shooter.useFourBallControl(() -> feeding);
        shooter.startControl(0);
        tick(3375, false);
        double hold = .000184 * 3375;
        close(follower.power, hold, "zero steady error leaves only feedforward");
        feeding = true;
        tick(3375, true);
        tick(3375, true);
        close(follower.power, hold, "first 30 ms unchanged");
        tick(3375, true);
        close(follower.power, hold + .25, "60 ms assist");
        for (int i = 0; i < 10; i++) tick(3375, true);
        close(follower.power, hold + .25 * (1 - .25 * 45 / 65), "360 ms taper at target");
        tick(3375, true);
        close(follower.power, hold, "390 ms hold, no retrigger");
        feeding = false;
        tick(3375, false);
        feeding = true;
        for (int i = 0; i < 3; i++) tick(3375, true);
        close(follower.power, hold + .25, "new feed re-arms assist");
        feeding = false;
        tick(3375, false);
        close(follower.power, hold, "release drops assist");
        ok(shown("最近一次补偿").contains("+0.25"), "the pulse remains visible after RT release");
        ok(shown("送料补偿 指令 / 实加").equals("+0.000 / +0.000"), "current pulse ends");
        ok(shown("四球 P / I / D / F").equals("0.0023 / 0.000400 / 0.000020 / 0.000184"), "active PIDF values");
        ok(shown("四球补偿").equals("3375 / 0.0 / 0 / 0"), "four-ball metrics");
        feeding = true;
        tick(2975, true);
        for (int i = 0; i < 8; i++) tick(3375, true);
        feeding = false;
        tick(3375, false);
        ok(shown("最近一次补偿").contains("跳过"), "out-of-band start replaces the previous result");
        shooter.startControl(now);
        feeding = true;
        tick(3375, true);
        feeding = false;
        tick(3375, false);
        ok(shown("最近一次补偿").contains("未进入"), "RT was released before the pulse");
        shooter.startControl(now);
        feeding = true;
        for (int i = 0; i < 3; i++) tick(3335, true);
        close(follower.power, hold + .0028 * 40 + .0004 * 40 * .06 + .25, "I also acts during feeding");
        feeding = false;
        tick(3375, false);
        shooter.startControl(now);
        feeding = true;
        for (int i = 0; i < 3; i++) tick(3306, true);
        close(follower.power, 1, "motor power limited");
        feeding = false;
        tick(3375, false);
        ok(shown("最近一次补偿").contains("+0.18"), "displayed peak accounts for saturation");
        shooter.startControl(now);
        shooter.toggleFourBall();
        tick(3375, false);
        close(follower.power, ShooterDashboardConstants.F * 3375, "L3 returns to Dashboard");
        shooter.toggleFourBall();
        shooter.toggleDistanceRpm();
        tick(3375, false);
        close(shooter.getRequestedRpm(), 3400, "match table still drives setpoint");
        shooter.toggleDistanceRpm();
        shooter.setTargetRpm(0);
        tick(3375, false);
        close(follower.power, 0, "zero target with assist enabled");
    }

    private void pidfCheck() {
        shooter.useFourBallControl(() -> feeding);
        shooter.startControl(0);
        double hold = .000184 * 3375;
        tick(3375, false);
        tick(3335, false); // filtered = 3355 RPM, error = 20 RPM
        double i = .0004 * 20 * .03;
        double d = .000020 * 20 / (.080 + .030);
        close(follower.power, hold + .0023 * 20 + i + d, "D opposes deceleration, I integrates by time");
        tick(3395, false);
        close(follower.power, hold + i + (.080 * d - .000020 * 20) / .110, "D damps recovery");
        shooter.startControl(now);
        tick(3355, false);
        for (int n=0; n<140; n++) tick(3355, false);
        close(follower.power, hold + .0023 * 20 + .025, "I clamp");
        feeding = true;
        tick(3355, true);
        close(follower.power, hold + .0028 * 20 + .025, "starting feed preserves I");
        feeding = false;
        shooter.startControl(now);
        tick(3375, false);
        shooter.setTargetRpm(3400);
        tick(3375, false);
        close(follower.power, .000184 * 3400 + .0023 * 25 + .0004 * 25 * .03, "no target derivative kick");
        shooter.setTargetRpm(3375);
        shooter.startControl(now);
        tick(3375, false);
        tick(3075, false);
        close(follower.power, hold + .0023 * 150 + .020, "D clamps, no windup on a large drop");
        now += .25;
        tick(3375, false);
        close(follower.power, hold + .0023 * (3375-shooter.getFilteredRpm()), "late frame skips I and D");
        shooter.toggleFlywheel();
        tick(0, false);
        shooter.toggleFlywheel();
        tick(3375, false);
        close(follower.power, hold, "restart clears feedback");
        feeding = true;
        shooter.startControl(now);
        for (int n=0; n<10; n++) tick(3306, true);
        feeding = false;
        tick(3306, false);
        close(follower.power, hold + .0023 * 69 + .0004 * 69 * .06, "assist saturation stops I");
    }

    private void assistCheck() {
        shooter.useFourBallControl(() -> feeding);
        double hold = .000184 * 3375;
        for (int error : new int[]{-10, 0, 10, 20, 30}) {
            shooter.startControl(now);
            feeding = true;
            double base = hold + .0028 * error;
            tick(3375 - error, true);
            close(follower.power, base, "feed gain, no instant pulse");
            now += .01;
            tick(3375 - error, true);
            close(follower.power, base + .0004 * error * .04 + .10, "40 ms partial assist");
            for (int n=0; n<10; n++) tick(3375 - error, true);
            double taper = error >= 20 ? 0 : error == 10 ? .5 : 1;
            close(follower.power, base + .0004 * error * .34 + .25 - .0625 * 25 / 65 * taper,
                    "340 ms taper adapts to recovery");
            for (int n=0; n<15; n++) tick(3375 - error, true);
            close(follower.power, base + .0004 * error * .79, "790 ms feed gain");
            tick(3375 - error, true);
            close(follower.power, hold + .0023 * error + .0004 * error * .82, "held RT returns to idle gain");
            feeding = false;
            tick(3375 - error, false);
        }
    }

    // Reconstruct the old PF on the measured input before checking the new assist and bounded I+D.
    private void replay(String file) throws java.io.IOException {
        shooter.useFourBallControl(() -> feeding);
        shooter.startControl(0);
        double worst = 0, worstPF = 0, feedStartMs = Double.NaN;
        int count = 0;
        for (String line : java.nio.file.Files.readAllLines(java.nio.file.Paths.get(file))) {
            if (line.startsWith("ms,")) continue;
            String[] v = line.split(",");
            double ms = Double.parseDouble(v[0]);
            encoder.rpm = Double.parseDouble(v[1]);
            double feedMs = Double.parseDouble(v[4]);
            feeding = feedMs >= 0 && feedMs < 1200;
            if (feedMs == 0) feedStartMs = ms;
            double pulse = v.length >= 6 ? Double.parseDouble(v[5]) : feedMs >= 55 && feedMs < 380 ? .25 : 0;
            // The Hub rounded time to whole ms. At 55 ms transit1 was still off,
            // transit2 was on. Use the recorded switch state within that rounding interval.
            if (v.length >= 6 && (feedMs == 55 || feedMs == 380)) {
                boolean afterBoundary = feedMs == 55 ? pulse > 0 : pulse == 0;
                ms = feedStartMs + feedMs + (afterBoundary ? .25 : -.25);
            }
            shooter.updateControl(ms / 1000.0, Double.NaN);
            ok(shooter.isFlywheelEnabled() && !shooter.hasFeedbackFault(), "recorded run valid");
            double error = 3375 - shooter.getFilteredRpm();
            double pf = Math.min(1, Math.max(0, 3375 * .000184 + .0023 * error + pulse));
            worstPF = Math.max(worstPF, Math.abs(pf - Double.parseDouble(v[3])/10000));
            double elapsed = feeding ? ms - feedStartMs : -1;
            double gain = elapsed >= 0 && elapsed < 800 ? .0028 : .0023;
            double ramp = Math.max(0, Math.min(1, (elapsed - 30) / 25));
            double recovered = Math.max(0, Math.min(1, (20 - error) / 20));
            double assist = elapsed < 380 ? .25 * ramp - .0625 * Math.max(0, elapsed - 315) / 65 * recovered : 0;
            double reference = Math.min(1, Math.max(0, 3375 * .000184 + gain * error + assist));
            worst = Math.max(worst, Math.abs(follower.power - reference));
            count++;
        }
        System.out.println(file + " samples=" + count + " worst duty delta=" + worst);
        ok(count > 150 && worstPF < .012, "original bench replay");
        ok(worst > .001 && worst <= .045001, "new feedback is active and limited");
    }

    private void run() {
        shooter.startControl(0);
        ok(!shooter.isSysIdEnabled(), "all opmodes start in PIDF");
        tick(3375, true);
        close(follower.power, 3375 * ShooterDashboardConstants.F, "unchanged PIDF");
        tick(3175, true);
        tick(3475, false);
        ok(shown("PIDF").equals("3375 / 50.0 / 100 / 0"), "PIDF feed only");
        shooter.toggleSysId();
        shooter.toggleManualPower();
        ok(shooter.isSysIdEnabled() && !shooter.isManualPower(), "manual cannot override SysId");
        double p = ShooterDashboardConstants.P;
        shooter.adjustSelectedGain(1);
        close(ShooterDashboardConstants.P, p, "no edits to Dashboard");
        tick(3375, true);
        close(follower.power, .6290748958333333, "SysId nominal duty");
        tick(3175, true);
        close(shooter.getFilteredRpm(), 3275, "one shared filter");
        close(follower.power, .7463718958333333, "100 RPM below target");
        tick(3675, true);
        close(follower.power, .5117778958333333, "100 RPM above target");
        tick(3275, false);
        ok(shown("SysId 2").equals("3375 / 66.7 / 100 / 100"), "SysId feed only");
        ok(shown("PIDF").equals("3375 / 50.0 / 100 / 0"), "previous PIDF held");
        shooter.toggleSysId();
        tick(3375, false);
        close(follower.power, 3375 * ShooterDashboardConstants.F, "old integral cleared");
        shooter.toggleManualPower();
        shooter.toggleSysId();
        tick(3375, true);
        close(follower.power, ShooterConstants.INITIAL_MANUAL_POWER, "manual untouched");
        shooter.toggleManualPower();
        shooter.toggleSysId();
        shooter.toggleDistanceRpm();
        tick(3375, false);
        close(shooter.getRequestedRpm(), 3400, "same table");
        shooter.toggleDistanceRpm();
        shooter.setTargetRpm(0);
        tick(0, false);
        close(follower.power, 0, "zero target omits kS");
        shooter.setTargetRpm(3375);
        shooter.toggleFlywheel();
        tick(0, false);
        close(follower.power, 0, "disabled");
        shooter.toggleFlywheel();
        tick(0, false);
        close(follower.power, 1, "spinup clipped");
        for (int i=0; i<18; i++) tick(0, false);
        ok(!shooter.isFlywheelEnabled() && follower.power == 0 && shooter.hasFeedbackFault(), "stall locks firing");
        for (double bad : new double[] {Double.NaN, -500, 4800}) {
            shooter.toggleFlywheel();
            tick(bad, false);
            ok(!shooter.isFlywheelEnabled() && follower.power == 0, "bad sensor stops");
        }
        shooter.toggleFlywheel();
        tick(3375, true);
        ok(!shooter.hasFeedbackFault(), "explicit restart after valid feedback");
        ok(shown("SysId 2").equals("3375 / 0.0 / 0 / 0"), "fresh feed replaces last result");
        shooter.stop();
        close(follower.power, 0, "STOP");
        ok(!new ShooterComparisonCheck().shooter.isSysIdEnabled(), "new opmode resets to PIDF");
    }

    public static void main(String[] args) throws java.io.IOException {
        new ShooterComparisonCheck().run();
        new ShooterComparisonCheck().fourBallCheck();
        new ShooterComparisonCheck().assistCheck();
        new ShooterComparisonCheck().pidfCheck();
        for (String file : args) new ShooterComparisonCheck().replay(file);
        System.out.println("Shooter PIDF vs SysId checks passed: " + checks);
    }
}
