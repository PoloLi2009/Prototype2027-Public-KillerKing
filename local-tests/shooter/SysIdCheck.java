package org.firstinspires.ftc.teamcode.tests.sysid;

import java.util.Locale;
import java.util.Random;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterTuningSession;
import static org.firstinspires.ftc.teamcode.tests.sysid.SysIdSession.Phase.*;

/** Deterministic synthetic plant, never reads or writes hardware. */
public final class SysIdCheck {
    static final double KS = .7, KV = .002, KA = .00224;
    final Random rng = new Random(5449);
    final SysIdSession s = new SysIdSession(ShooterTuningSession.Settings.capture());
    double t, rpm;
    int feedStarts;

    static void check(boolean b, String text) {
        if (!b) throw new AssertionError(text);
    }

    void stopped() {
        check(s.power == 0 && !s.gate && s.intake == 0, "actuators stopped");
    }

    void step(String buttons, double battery, boolean merged) {
        double dt = .016 + rng.nextDouble() * .017;
        double equilibrium = (s.power * battery - KS) / KV;
        if (s.phase == FEED) {
            if (merged) equilibrium -= 1250;
            else if (((int)(t*1000)) % 280 < 65) equilibrium -= 2300;
        }
        rpm = Math.max(0, equilibrium + (rpm - equilibrium) * Math.exp(-dt * KV / KA));
        t += dt;
        double measured = Math.rint((rpm + rng.nextGaussian()*6) / 2.14) * 2.14;
        boolean feeding = s.phase == FEED;
        s.tick(t, measured, battery, buttons.contains("A"), buttons.contains("X"), buttons.contains("Y"),
                buttons.contains("B"), buttons.contains("LT"), buttons.contains("LB"));
        if (!feeding && s.phase == FEED) feedStarts++;
        check(s.power >= 0 && s.power <= 1, "duty");
        if (s.emptyRun()) check(s.intake == 0 && !s.gate, "no feeding during identification");
    }

    void identify() {
        step("", 13, false);
        for (int n=0; n<1500 && s.phase != CAPTURED; n++) step("A", 13 - .08*s.power, false);
        check(s.phase == CAPTURED, "capture " + s.status);
        stopped();
        step("", 13, false);
        step("X", 13, false);
        check(s.phase == READY, "fit " + s.status);
        FlywheelModel m = s.model;
        System.out.printf(Locale.US, "SIM kS %.5f kV %.8f kA %.8f P %.7f RMS %.4f V%n",
                m.kS, m.kV, m.kA, m.kP, m.rmsVolts);
        check(Math.abs(m.kS-KS)<.12 && Math.abs(m.kV/KV-1)<.05 && Math.abs(m.kA/KA-1)<.08, "fit accuracy");
        check(m.kP > 0 && m.kP <= m.maxP, "bounded gain");
        check(m.volts(0, 20, m.kP) == 0, "no static friction feedforward at rest");
    }

    void coast() {
        for (int n=0; n<350 && rpm>20; n++) step("", 12, false);
        step("", 12, false);
    }

    public static void main(String[] args) {
        SysIdCheck test = new SysIdCheck();
        test.step("A", 13, false);
        test.stopped();
        test.step("", 13, false);
        test.step("Y", 13, false);
        test.stopped();
        test.step("A", 13, false);
        test.step("A", 13, false);
        test.step("", 13, false);
        test.stopped();
        check(test.s.phase == IDLE && test.s.capture == null, "release cancels");
        test.identify();
        test.coast();
        test.step("LT", 12, false);
        check(test.s.intake == 1 && !test.s.gate, "loading");
        test.step("", 12, false);
        test.step("Y", 12, false);
        for (int n=0; n<300 && test.s.phase != FEED; n++) test.step("", 12, false);
        check(test.s.phase == FEED, "ready before feed");
        test.step("B", 12, false);
        test.stopped();
        check(test.s.index == 0 && test.s.counts[0] == 0, "cancel keeps group");
        test.feedStarts = 0;
        double lowVoltageDuty = 0, highVoltageDuty = 0;
        for (int group : new int[]{0,1,2,2,1,0}) {
            test.coast();
            check(test.s.index == group, "balanced order");
            double v = test.s.pass == 0 ? 13.4 : 11.5;
            for (int k=0; k<330; k++) {
                test.step("Y", v, test.s.pass == 1);
                if (group == 0 && test.s.phase == OPEN) {
                    if (test.s.pass == 0) highVoltageDuty = test.s.power;
                    else lowVoltageDuty = test.s.power;
                }
            }
            test.stopped();
            check(test.s.last != null && test.s.last.valid && !test.s.rejected[group], "round " + test.s.status);
        }
        check(test.s.phase == DONE && test.s.winner >= 0 && test.feedStarts == 6, "no repeat on held Y");
        check(lowVoltageDuty > highVoltageDuty && Math.abs(lowVoltageDuty*11.5-highVoltageDuty*13.4) < .5, "voltage compensation");
        for (double[] fault : new double[][]{{0,Double.NaN,.02},{0,9,.02},{4900,12,.02},
                {-200,12,.02},{Double.NaN,12,.02},{200,12,.2}}) {
            SysIdCheck bad = new SysIdCheck();
            bad.step("",12,false);
            bad.step("A",12,false);
            bad.step("A",12,false);
            bad.s.tick(bad.t+fault[2],fault[0],fault[1],true,false,false,false,false,false);
            bad.stopped();
            check(bad.s.phase == IDLE, "sensor / gap fault");
        }
        SysIdCheck stuck = new SysIdCheck();
        stuck.step("", 12, false);
        for (int k=1; k<170; k++) stuck.s.tick(stuck.t+k*.02,0,12,true,false,false,false,false,false);
        stuck.stopped();
        check(stuck.s.phase == IDLE, "stalled encoder");
        FlywheelModel.Capture singular = new FlywheelModel.Capture();
        for (int k=0; k<360; k++) singular.add(k>180,.02,3500,8);
        try {
            singular.fit(.03,3375);
            throw new AssertionError("degenerate data accepted");
        } catch (IllegalArgumentException expected) { /* no recommendation */ }
        System.out.println("SysId simulation passed: noisy fit, variable dt, two voltages, 6 volleys, cancel and faults");
    }
}
