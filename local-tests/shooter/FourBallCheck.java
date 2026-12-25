package org.firstinspires.ftc.teamcode.tests;

import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterDashboardConstants;
import static org.firstinspires.ftc.teamcode.tests.ShooterTuningCheck.*;
import static org.firstinspires.ftc.teamcode.tests.FourBallTrial.Phase.*;

/** Replays synthetic encoder traces through the real controller and timed feed. */
public final class FourBallCheck {
    final Rig rig = new Rig();
    final FourBallSession session = new FourBallSession();
    final FourBallTrial trial = new FourBallTrial(rig.shooter, rig.intake, rig.gate, session);
    final double target = session.settings.target;

    void step(double rpm) {
        rig.encoder.rpm = rpm;
        time += .02;
        trial.tick(time, rig.gp);
    }

    void begin() {
        rig.gp.a = false;
        step(target);
        rig.gp.a = true;
        for (int k = 0; k < 35 && trial.phase != FEED; k++) step(target);
        ok(trial.phase == FEED && rig.gate.isOpen() && rig.intake.getFeedPower() > 0, "starts feed");
    }

    void stopped() {
        ok(!rig.gate.isOpen() && rig.intake.getFeedPower() == 0 && rig.intake.getIntakePower() == 0
                && rig.encoder.power == 0 && rig.follower.power == 0, "all stopped");
    }

    void fire(int balls, double dip) {
        fire(balls, dip, 0);
    }

    void fire(int balls, double dip, double variation) {
        begin();
        for (int k = 0; k < 125; k++) {
            boolean hit = k / 11 < balls && k % 11 >= 2 && k % 11 < 5;
            double offset = k < balls * 11 ? (k / 11 % 2 == 0 ? variation : -variation) : 0;
            step(target + offset - (hit ? dip : 0));
        }
        stopped();
        ok(trial.phase == IDLE || trial.phase == DONE, "held A never restarts");
    }

    public static void main(String[] args) {
        FourBallCheck t = new FourBallCheck();
        t.rig.gp.a = true;
        t.step(t.target);
        t.stopped();
        t.begin();
        t.rig.gp.b = true;
        t.step(t.target);
        t.stopped();
        t.rig.gp.b = false;
        t.begin();
        time += .2;
        t.step(t.target);
        t.stopped();
        ok(t.session.current().count == 0 && t.session.current() == t.session.groups.get(0),
                "cancel and sampling gaps must not advance");
        FourBallCheck merged = new FourBallCheck();
        merged.begin();
        for (int k = 0; k < 125; k++) merged.step(merged.target - (k >= 2 && k < 53 ? 150 : 0));
        merged.stopped();
        ok(merged.session.groups.get(0).count == 1 && merged.trial.result.feedError > 100,
                "one sustained dip counts as a complete volley");
        merged.fire(0, 0);
        merged.fire(3, 180);
        merged.fire(5, 180);
        ok(merged.session.current() == merged.session.groups.get(4),
                "zero, three or five dips all advance");
        ok(measured(settings(), 0, 0).valid == false, "original tuner retains its load check");
        int n = t.session.groups.size();
        ok(n == 7 + (ShooterDashboardConstants.I > 0 ? 1 : 0) + (ShooterDashboardConstants.D > 0 ? 1 : 0),
                "zero I or D has no negative-step candidate");
        for (int k = 0; k < n * 2; k++) {
            int index = k < n ? k : 2*n - 1 - k;
            ok(t.session.current() == t.session.groups.get(index), "balanced order");
            t.fire(4, index == 2 ? 130 : 220);
            ok(t.trial.result.valid, "valid timed feed");
        }
        ok(t.trial.phase == DONE && t.session.winner() == t.session.groups.get(2), "best trace wins");
        close(ShooterDashboardConstants.P, t.session.groups.get(0).p, "no Dashboard overwrite");
        FourBallCheck pair = new FourBallCheck();
        pair.fire(4, 180, 35);
        pair.fire(4, 180, 0);
        ok(pair.session.groups.get(1).score() < pair.session.groups.get(0).score(),
                "equal nominal average and drop: prefer lower whole-window deviation");
        pair.begin();
        pair.step(0);
        for (int k = 0; k < 12; k++) pair.step(0);
        pair.stopped();
        ok(pair.session.current().count == 0, "lost encoder cannot produce a score");
        pair.begin();
        pair.step(pair.target * 1.3);
        pair.stopped();
        pair.rig.gp.x = true;
        pair.step(pair.target);
        ok(pair.session.groups.get(2).excluded != null, "operator can exclude after a failed run");
        FourBallSession s = new FourBallSession();
        while (s.current() != null) s.accept(s.current() == s.groups.get(0) ? 100 : 98);
        ok(s.winner() == s.groups.get(0), "small differences keep baseline");
        s = new FourBallSession();
        while (s.current() != null) s.exclude("skip");
        ok(s.winner() == null, "no fabricated winner");
        System.out.println("Four-ball checks passed: " + checks);
    }
}
