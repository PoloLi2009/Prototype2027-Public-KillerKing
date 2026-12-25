package org.firstinspires.ftc.teamcode.tests;

import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterDashboardConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterLiveTuningConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterTuningSession;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** One fixed RPM per session. No changes to the shared Dashboard gains. */
final class FourBallSession {
    final ShooterTuningSession.Settings settings;
    final List<Candidate> groups = new ArrayList<>();
    private int pass, index;

    static final class Candidate {
        final String name;
        final double p, i, d, f;
        int count;
        double total, worst;
        String excluded;

        Candidate(String name, double p, double i, double d, double f) {
            this.name = name;
            this.p = p;
            this.i = i;
            this.d = d;
            this.f = f;
        }

        double score() {
            return count == 0 ? Double.POSITIVE_INFINITY : 0.75 * total / count + 0.25 * worst;
        }

        String gains() {
            return String.format(Locale.US, "P %.8f  I %.8f  D %.9f  F %.8f", p, i, d, f);
        }
    }

    FourBallSession() {
        settings = ShooterTuningSession.Settings.capture();
        double p = settings.p, f = settings.f;
        double i = ShooterDashboardConstants.I, d = ShooterDashboardConstants.D;
        if (!Double.isFinite(i * 1.5) || !Double.isFinite(d * 1.5) || i < 0 || d < 0) {
            throw new IllegalArgumentException("检查 I、D，必须是有限非负数");
        }
        groups.add(new Candidate("基准", p, i, d, f));
        groups.add(new Candidate("P-20%", p * .8, i, d, f));
        groups.add(new Candidate("P+20%", p * 1.2, i, d, f));
        if (i > 0) groups.add(new Candidate("I-50%", p, i * .5, d, f));
        groups.add(new Candidate("I+", p, i == 0 ? f * .25 : i * 1.5, d, f));
        if (d > 0) groups.add(new Candidate("D-50%", p, i, d * .5, f));
        // Start with 2 ms of derivative action when the original controller has D disabled.
        groups.add(new Candidate("D+", p, i, d == 0 ? p * .002 : d * 1.5, f));
        groups.add(new Candidate("F-3%", p, i, d, f * .97));
        groups.add(new Candidate("F+3%", p, i, d, f * 1.03));
    }

    Candidate current() {
        return pass >= settings.minimumVolleys ? null : groups.get(index);
    }

    int round() { return pass + 1; }

    // Reverse the order every pass so the same group does not always get the freshest battery.
    private void advance() {
        do {
            int next = index + (pass % 2 == 0 ? 1 : -1);
            if (next < 0 || next >= groups.size()) pass++;
            else index = next;
        } while (current() != null && current().excluded != null);
    }

    void exclude(String reason) {
        current().excluded = reason;
        advance();
    }

    void accept(double score) {
        if (!Double.isFinite(score) || score < 0) throw new IllegalArgumentException("无效评分");
        Candidate c = current();
        c.total += score;
        c.worst = Math.max(c.worst, score);
        c.count++;
        advance();
    }

    Candidate winner() {
        if (current() != null) return null;
        Candidate best = null;
        for (Candidate c : groups) {
            if (c.excluded == null && c.count == settings.minimumVolleys
                    && (best == null || c.score() < best.score())) best = c;
        }
        Candidate base = groups.get(0);
        if (best != null && base.excluded == null
                && best.score() >= base.score() * (1 - ShooterLiveTuningConstants.BASELINE_IMPROVEMENT_FRACTION))
            return base;
        return best;
    }

    // Score every sample across the feed and recovery windows, independent of ball spacing.
    String finishVolley(ShooterTuningSession.Result result) {
        String name = current().name;
        if (!result.valid) return result.reason + "，重测";
        if (result.overshoot > settings.maxOvershoot) {
            exclude("过冲");
            return name + " 过冲超限，已排除";
        }
        // Add a penalty for the deepest underspeed even if it was brief.
        double score = result.score + .20 * Math.max(0, settings.target - result.lowest);
        if (!Double.isFinite(score)) return "采样异常，重测";
        accept(score);
        return String.format(Locale.US, "%s 得分 %.1f | 送料平均绝对误差 %.1f RPM",
                name, score, result.feedError);
    }
}
