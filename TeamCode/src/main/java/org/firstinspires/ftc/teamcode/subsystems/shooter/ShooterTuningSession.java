package org.firstinspires.ftc.teamcode.subsystems.shooter;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Real-volley results, counterbalanced trial order and selection. No hardware or simulated braking. */
public final class ShooterTuningSession {
    public static final class Settings {
        public final double target, p, f, feedSeconds, recoverySeconds, minDrop, maxOvershoot;
        public final int minimumVolleys;
        public Settings(double target, double p, double f, double feed, double recovery, int volleys,
                        double minDrop, double maxOvershoot) {
            if (!finite(target, p, f, p*1.25, f*1.03, feed, recovery, minDrop, maxOvershoot)
                    || target < 1000 || target > ShooterConstants.MAX_RPM || p <= 0 || f <= 0
                    || feed < 0.2 || feed > 3 || recovery < 0.5 || recovery > 3
                    || volleys < 2 || volleys > 10 || minDrop < 20 || maxOvershoot <= 0) {
                throw new IllegalArgumentException("检查调参配置：RPM 1000–6000、P/F 正数、送料 0.2–3s、恢复 0.5–3s、每组 2–10 轮");
            }
            this.target=target; this.p=p; this.f=f; feedSeconds=feed; recoverySeconds=recovery;
            minimumVolleys=volleys; this.minDrop=minDrop; this.maxOvershoot=maxOvershoot;
        }
        public static Settings capture() {
            return new Settings(ShooterLiveTuningConstants.TARGET_RPM, ShooterDashboardConstants.P,
                    ShooterDashboardConstants.F, ShooterLiveTuningConstants.FEED_SECONDS,
                    ShooterLiveTuningConstants.RECOVERY_SECONDS, ShooterLiveTuningConstants.MIN_VOLLEYS_PER_CANDIDATE,
                    ShooterLiveTuningConstants.MIN_LOAD_DROP_RPM, ShooterLiveTuningConstants.MAX_OVERSHOOT_RPM);
        }
    }
    public static final class Result {
        public final boolean valid;
        public final String reason;
        public final double feedError, recoveryError, overshoot, recoveryTime, lowest, score;
        private Result(boolean valid, String reason, double feed, double recovery, double overshoot,
                       double recoveryTime, double lowest, double jitter) {
            this.valid=valid; this.reason=reason; feedError=feed; recoveryError=recovery;
            this.overshoot=overshoot; this.recoveryTime=recoveryTime; this.lowest=lowest;
            score=feed + 0.5*recovery + 0.25*overshoot + 25*recoveryTime + 0.5*jitter;
        }
    }
    public static final class Candidate {
        public final int index;
        public final String name;
        public final double p, f;
        private final List<Result> results = new ArrayList<>();
        private int readinessFailures;
        public String disqualified;
        private Candidate(int index, String name, double p, double f) { this.index=index; this.name=name; this.p=p; this.f=f; }
        public int count() { return results.size(); }
        public double meanScore(int count) {
            double sum=0, worst=0;
            for(int i=0;i<count;i++) { double score=results.get(i).score; sum+=score; worst=Math.max(worst,score); }
            return count==0 ? Double.NaN : sum/count + 0.25*worst;
        }
        public double worstOvershoot(int count) {
            double worst=0; for(int i=0;i<count;i++) worst=Math.max(worst,results.get(i).overshoot); return worst;
        }
        public String summary(int count) {
            return String.format(Locale.US,"%d %s | P %.6f F %.6f | %d轮 | 得分 %.1f | 过冲 %.1f RPM%s",
                    index+1,name,p,f,count(),meanScore(count),worstOvershoot(count),disqualified==null?"":" | "+disqualified);
        }
    }
    public static final class Metrics {
        private final Settings settings;
        private final double baseline, jitter, start, feedEnd;
        private double previous, feedArea, recoveryArea, feedDuration, recoveryDuration;
        private double lowest=Double.POSITIVE_INFINITY, overshoot, bandSince=Double.NaN, recoveredAt=Double.NaN;
        private String invalid;
        public Metrics(Settings settings, double baseline, double jitter, double start) {
            this.settings=settings; this.baseline=baseline; this.jitter=jitter;
            this.start=start; previous=start; feedEnd=start+settings.feedSeconds;
        }
        public void sample(double now, double rpm) {
            if (!finite(now,rpm) || now < previous || rpm < 100) { invalid="编码器数据无效或转速过低"; return; }
            double dt=now-previous;
            if(dt>ShooterLiveTuningConstants.MAX_SAMPLE_GAP_SECONDS) invalid="采样中断超过 200 ms";
            double end=Math.min(now, feedEnd+settings.recoverySeconds);
            double feed=Math.max(0,Math.min(end,feedEnd)-Math.max(previous,start));
            double recover=Math.max(0,end-Math.max(previous,feedEnd));
            double error=Math.abs(settings.target-rpm);
            feedArea+=error*feed; recoveryArea+=error*recover; feedDuration+=feed; recoveryDuration+=recover;
            lowest=Math.min(lowest,rpm); overshoot=Math.max(overshoot,Math.max(0,rpm-settings.target));
            if(now>=feedEnd && error<=ShooterLiveTuningConstants.READY_TOLERANCE_RPM) {
                if(!Double.isFinite(bandSince)) bandSince=now;
                if(!Double.isFinite(recoveredAt) && now-bandSince>=ShooterLiveTuningConstants.RECOVERED_HOLD_SECONDS)
                    recoveredAt=Math.max(0,bandSince-feedEnd);
            } else bandSince=Double.NaN;
            previous=now;
        }
        public Result finish() {
            return finish(true);
        }
        /** The operator supplies four balls. A continuous load may produce no distinct dips. */
        public Result finishTimedVolley() {
            return finish(false);
        }
        private Result finish(boolean requireLoadDrop) {
            String reason=invalid;
            if(reason==null && (feedDuration<settings.feedSeconds*.8 || recoveryDuration<settings.recoverySeconds*.8)) reason="采样时间不足";
            if(requireLoadDrop && reason==null && baseline-lowest<settings.minDrop) reason="未检测到足够的真实射球掉速，请补球后重测";
            double recovery=Double.isFinite(recoveredAt)?recoveredAt:settings.recoverySeconds+ShooterLiveTuningConstants.RECOVERED_HOLD_SECONDS;
            double feedError=feedDuration>0?feedArea/feedDuration:Double.NaN;
            double recoveryError=recoveryDuration>0?recoveryArea/recoveryDuration:Double.NaN;
            if(reason==null && !finite(feedError,recoveryError,overshoot,recovery,jitter)) reason="测试结果无效";
            return new Result(reason==null,reason==null?"有效":reason,feedError,recoveryError,overshoot,recovery,lowest,jitter);
        }
    }
    public final Settings settings;
    private final List<Candidate> candidates = new ArrayList<>();
    private int cycle, position;
    public ShooterTuningSession(Settings settings) {
        this.settings=settings;
        candidates.add(new Candidate(0,"当前基准",settings.p,settings.f));
        candidates.add(new Candidate(1,"P -25%",settings.p*.75,settings.f));
        candidates.add(new Candidate(2,"P +25%",settings.p*1.25,settings.f));
        candidates.add(new Candidate(3,"F -3%",settings.p,settings.f*.97));
        candidates.add(new Candidate(4,"F +3%",settings.p,settings.f*1.03));
    }
    public List<Candidate> candidates() { return java.util.Collections.unmodifiableList(candidates); }
    public Candidate current() { return candidates.get(cycle%2==0?position:candidates.size()-1-position); }
    public int cycle() { return cycle+1; }
    public void accept(Result result) {
        if(!result.valid) throw new IllegalArgumentException("Invalid volleys must not advance a trial");
        current().results.add(result); advance();
    }
    public void readinessFailure() {
        Candidate c=current();
        if(++c.readinessFailures>=2) { c.disqualified="两次不能稳定到速，排除"; advance(); }
    }
    private void advance() {
        for(int i=0;i<candidates.size();i++) {
            if(++position==candidates.size()) { position=0; cycle++; }
            if(current().disqualified==null) return;
        }
    }
    public int balancedVolleys() {
        int minimum=Integer.MAX_VALUE;
        for(Candidate c:candidates) if(c.disqualified==null) minimum=Math.min(minimum,c.count());
        return minimum==Integer.MAX_VALUE?0:minimum;
    }
    public Candidate best() {
        int n=balancedVolleys();
        if(n<settings.minimumVolleys) return null;
        Candidate best=null;
        for(Candidate c:candidates) {
            if(c.disqualified!=null || c.worstOvershoot(n)>settings.maxOvershoot || !Double.isFinite(c.meanScore(n))) continue;
            if(best==null || c.meanScore(n)<best.meanScore(n)) best=c;
        }
        Candidate baseline=candidates.get(0);
        if(best!=null && baseline.disqualified==null && baseline.worstOvershoot(n)<=settings.maxOvershoot
                && best.meanScore(n)>=baseline.meanScore(n)*(1-ShooterLiveTuningConstants.BASELINE_IMPROVEMENT_FRACTION)) return baseline;
        return best;
    }
    public static boolean finite(double...values) { for(double value:values) if(!Double.isFinite(value)) return false; return true; }
}
