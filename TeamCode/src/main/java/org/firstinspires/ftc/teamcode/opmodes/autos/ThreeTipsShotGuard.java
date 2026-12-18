package org.firstinspires.ftc.teamcode.opmodes.autos;

/** One closed-gate wait. Time comes from the autonomous clock, never from a blocking sleep. */
final class ThreeTipsShotGuard {
    enum Action { WAIT, PAUSE_FEED, OPEN, TIMEOUT }

    private static final double RPM_TOLERANCE = 100;
    private static final double RPM_STABLE_SECONDS = 0.10;
    private static final double RPM_DROP_SECONDS = 0.10;
    private static final double PREFEED_SECONDS = 1.0;
    private static final double PRELOAD_TIMEOUT_SECONDS = 3.0;
    private static final double SHOT_TIMEOUT_SECONDS = 4.8;

    private double readySince, outsideSince;
    private boolean paused;

    ThreeTipsShotGuard() {
        reset();
    }

    void reset() {
        paused = false;
        resetSamples();
    }

    void resetSamples() {
        readySince = outsideSince = -1;
    }

    boolean paused() {
        return paused;
    }

    static boolean expired(double elapsed, boolean preload) {
        return elapsed >= (preload ? PRELOAD_TIMEOUT_SECONDS : SHOT_TIMEOUT_SECONDS);
    }

    Action update(double now, double elapsed, boolean preload, double prefeedSince,
                  double target, double rpm, double off, double headingError,
                  double stillSeconds, boolean aimed) {
        if (expired(elapsed, preload)) return Action.TIMEOUT;
        boolean inBand = target > RPM_TOLERANCE && Double.isFinite(target)
                && Double.isFinite(rpm) && Math.abs(target - rpm) <= RPM_TOLERANCE;
        if (inBand) {
            outsideSince = -1;
            if (readySince < 0) readySince = now;
        } else {
            readySince = -1;
            if (outsideSince < 0) outsideSince = now;
        }

        // Pickup may already have started prefeeding. Pause only after a full second
        // of actual feed, and never turn it back on against the closed gate.
        if (!(prefeedSince >= 0 && now - prefeedSince >= PREFEED_SECONDS)) return Action.WAIT;
        if (!paused && outsideSince >= 0 && now - outsideSince >= RPM_DROP_SECONDS) {
            paused = true;
            return Action.PAUSE_FEED;
        }
        if (readySince >= 0 && now - readySince >= RPM_STABLE_SECONDS
                && off <= 1.25 && headingError <= 5 && stillSeconds >= 0.10 && aimed) {
            return Action.OPEN;
        }
        return Action.WAIT;
    }
}
