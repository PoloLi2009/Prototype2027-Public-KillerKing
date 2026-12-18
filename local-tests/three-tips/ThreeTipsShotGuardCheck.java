package org.firstinspires.ftc.teamcode.opmodes.autos;

import org.firstinspires.ftc.teamcode.opmodes.autos.ThreeTipsShotGuard.Action;
import static org.firstinspires.ftc.teamcode.opmodes.autos.ThreeTipsShotGuard.Action.*;

/** Host-side traces of the actual pre-opening decision, not a flywheel simulation. */
public final class ThreeTipsShotGuardCheck {
    private static void expect(Action expected, Action actual, String scenario) {
        if (actual != expected) throw new AssertionError(scenario + ": " + actual + " instead of " + expected);
    }

    private static Action sample(ThreeTipsShotGuard g, double seconds, double rpm) {
        return g.update(seconds, seconds, false, 0, 3225, rpm, 0, 0, 0.2, true);
    }

    private static void normalShot() {
        ThreeTipsShotGuard g = new ThreeTipsShotGuard();
        expect(WAIT, sample(g, 0.80, 3125), "first sample");
        expect(WAIT, sample(g, 0.95, 3325), "prefeed incomplete");
        expect(WAIT, g.update(1.02, 1.02, false, 0, 3225, 3225, 1.26, 0, 1, true), "position");
        expect(WAIT, g.update(1.04, 1.04, false, 0, 3225, 3225, 0, 5.1, 1, true), "heading");
        expect(WAIT, g.update(1.06, 1.06, false, 0, 3225, 3225, 0, 0, 0.09, true), "still moving");
        expect(WAIT, g.update(1.08, 1.08, false, 0, 3225, 3225, 0, 0, 1, false), "turret");
        expect(OPEN, g.update(1.10, 1.10, false, 0, 3225, 3125, 1.25, 5, 0.10, true), "limits inclusive");
    }

    private static void recovery() {
        ThreeTipsShotGuard g = new ThreeTipsShotGuard();
        expect(WAIT, sample(g, 1.00, 3225), "building stable time");
        expect(WAIT, sample(g, 1.06, 3124), "brief dip");
        expect(WAIT, sample(g, 1.13, 3225), "dip broke stability");
        expect(WAIT, sample(g, 1.20, 0), "start severe dip");
        expect(WAIT, sample(g, 1.28, 0), "debounce");
        expect(PAUSE_FEED, g.update(1.32, 1.32, false, 0, 3225, 0, 6, 7, 0, false), "pause while approaching");
        expect(WAIT, sample(g, 1.39, 164), "single pause");
        expect(WAIT, sample(g, 1.43, 3225), "begin recovery");
        g.resetSamples();
        if (!g.paused()) throw new AssertionError("lost pose must not restart feed");
        expect(WAIT, sample(g, 1.59, 3225), "valid samples must restart after lost pose");
        expect(WAIT, sample(g, 1.65, 3225), "unstable recovery");
        expect(WAIT, g.update(1.71, 1.71, false, 0, 3225, 3225, 0, 0, 1, false), "aim still required");
        expect(OPEN, sample(g, 1.74, 3325), "stable after pause");
        g.reset();
        if (g.paused()) throw new AssertionError("pause carried into next shot");
        expect(WAIT, sample(g, 2.00, 3225), "new stage cannot reuse stable samples");
        expect(OPEN, sample(g, 2.12, 3225), "new stage");
    }

    private static void deadlines() {
        ThreeTipsShotGuard g = new ThreeTipsShotGuard();
        expect(WAIT, g.update(2.85, 2.85, true, 0, 3275, 3275, 0, 0, 1, true), "preload");
        expect(TIMEOUT, g.update(3, 3, true, 0, 3275, 3275, 0, 0, 1, true), "preload deadline beats open");
        g.reset();
        expect(WAIT, sample(g, 4.65, 3225), "normal deadline pending");
        expect(TIMEOUT, sample(g, 4.8, 3225), "normal deadline beats open");

        // Final measurements from the three Blue3Tips failures on 2026-12-18.
        // The two earlier low samples are synthetic, not reconstructed telemetry.
        for (double[] row : new double[][]{{3225,2913,.4,.2}, {3175,0,.5,.2}, {3225,164,.6,.1}}) {
            g.reset();
            expect(WAIT, g.update(14, 1, false, 12, row[0], 0, 0, 0, 1, true), "first low sample");
            expect(PAUSE_FEED, g.update(14.12, 1.12, false, 12, row[0], 0, 0, 0, 1, true), "pause");
            expect(TIMEOUT, g.update(17.81, 4.81, false, 12, row[0], row[1], row[2], row[3], 1, true),
                    "pause must not extend deadline at " + row[1] + " RPM");
        }
    }

    private static void missingSamples() {
        ThreeTipsShotGuard g = new ThreeTipsShotGuard();
        expect(WAIT, sample(g, .62, 0), "startup");
        expect(WAIT, sample(g, .88, 0), "no early pause during prefeed");
        expect(WAIT, sample(g, .94, 3225), "normal spin-up");
        expect(WAIT, g.update(1.12, 1.12, false, -1, 3225, 3225, 0, 0, 1, true), "no prefeed");
        if (sample(g, 1.14, Double.NaN) == OPEN) throw new AssertionError("invalid RPM opened gate");
        expect(WAIT, sample(g, 1.19, 3225), "invalid RPM must break stability");
        if (g.update(1.31, 1.31, false, 0, 3225, 3225, Double.NaN, 0, 1, true) == OPEN)
            throw new AssertionError("invalid position opened gate");
    }

    public static void main(String[] args) {
        normalShot();
        recovery();
        deadlines();
        missingSamples();
        System.out.println("ThreeTips shot guard passed: readiness, pause, recovery, resets, deadlines, invalid samples.");
    }
}
