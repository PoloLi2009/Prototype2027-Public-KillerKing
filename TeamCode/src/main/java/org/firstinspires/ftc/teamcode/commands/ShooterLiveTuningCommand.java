package org.firstinspires.ftc.teamcode.commands;

import com.acmerobotics.dashboard.FtcDashboard;
import com.arcrobotics.ftclib.command.CommandBase;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.gate.GateConstants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterDashboardConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterLiveTuningConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterTuningSession;
import java.util.function.DoubleSupplier;

/** Operator loads each real volley; no candidate may fire until a fresh A press. */
public final class ShooterLiveTuningCommand extends CommandBase {
    public enum State { LOADING, SETTLING, PREOPEN, FIRING, RECOVERING, RESULTS }
    private final Shooter shooter;
    private final Intake intake;
    private final Gate gate;
    private final Gamepad gamepad;
    private final DoubleSupplier clock;
    private final ShooterTuningSession session;
    private State state=State.LOADING;
    private String message="LT 进球 / LB 吐球，装相同数量后松开，按 A 射一轮";
    private boolean lastA,lastB,lastX,lastY,copied;
    private double waitStarted,stableSince=Double.NaN,gateOpened,feedStarted;
    private int stableCount;
    private double steadySum,steadySquares,baseline,jitter;
    private ShooterTuningSession.Metrics metrics;
    private ShooterTuningSession.Result lastResult;
    private int lastResultCandidate=-1;
    private ShooterTuningSession.Candidate winner;

    public ShooterLiveTuningCommand(Shooter shooter, Intake intake, Gate gate, Gamepad gamepad,
                                   DoubleSupplier clock, ShooterTuningSession.Settings settings) {
        this.shooter=shooter; this.intake=intake; this.gate=gate; this.gamepad=gamepad; this.clock=clock;
        session=new ShooterTuningSession(settings);
        addRequirements(shooter,intake,gate);
    }
    @Override public void initialize() {
        // Starting or holding A before START must not fire a volley.
        lastA=gamepad.a; lastB=gamepad.b; lastX=gamepad.x; lastY=gamepad.y;
        if(!shooter.isFlywheelEnabled()) shooter.toggleFlywheel();
        stopFeed(); applyCandidate();
    }
    private void applyCandidate() {
        ShooterTuningSession.Candidate c=session.current();
        shooter.setPowerOverride(Double.NaN);
        shooter.setGains(c.p,0,0,c.f);
        shooter.setTargetRpm(session.settings.target);
        shooter.startControl(clock.getAsDouble());
    }
    private void stopFeed() { intake.stop(); gate.setOpen(false); }
    private boolean active() { return state!=State.LOADING && state!=State.RESULTS; }
    private void abort(String reason) {
        stopFeed(); metrics=null; stableSince=Double.NaN; state=State.LOADING; message=reason;
    }
    @Override public void execute() {
        double now=clock.getAsDouble();
        boolean a=gamepad.a&&!lastA,b=gamepad.b&&!lastB,x=gamepad.x&&!lastX,y=gamepad.y&&!lastY;
        lastA=gamepad.a; lastB=gamepad.b; lastX=gamepad.x; lastY=gamepad.y;
        if(b) {
            winner=null; copied=false;
            if(session.current().disqualified!=null) { state=State.RESULTS; message="所有候选已排除，请 STOP 后重新配置"; }
            else { abort("已取消；本轮不计分。补好球后按 A 重测"); applyCandidate(); }
        }
        if(x && state!=State.RESULTS) {
            if(active()) abort("飞轮暂停，当前轮不计分");
            shooter.toggleFlywheel();
            message=shooter.isFlywheelEnabled()?"飞轮恢复；补球后按 A":"飞轮暂停，按 X 恢复";
        }
        if(y) {
            if(active()) abort("当前轮取消");
            if(session.balancedVolleys()>=session.settings.minimumVolleys) {
                winner=session.best(); state=State.RESULTS; stopFeed(); shooter.stop();
                message=winner==null?"所有已测候选均过冲或无效，不生成推荐；B 继续测试":"推荐已生成。A 导入 Dashboard 参数（所有程序都会用）；B 继续补测";
            } else message="尚未完成每组至少 "+session.settings.minimumVolleys+" 轮有效射球，继续补球按 A";
        }
        if(state==State.RESULTS) {
            // Keep encoder graphs current while coasting, without any control pulse to the motors.
            shooter.setPowerOverride(0);
            shooter.updateControl(now,Double.NaN);
            shooter.stop(); stopFeed();
            if(a && winner!=null) {
                ShooterDashboardConstants.P=winner.p; ShooterDashboardConstants.I=0; ShooterDashboardConstants.D=0;
                ShooterDashboardConstants.F=winner.f; ShooterDashboardConstants.TARGET_RPM=session.settings.target;
                FtcDashboard.getInstance().updateConfig();
                copied=true; message="已导入 ShooterDashboardConstants，所有程序都会用；重启 App 恢复代码里的值。B 可继续测试";
            }
            if(gamepad.left_bumper) intake.setPowers(-IntakeConstants.INTAKE_MOTOR_POWER,-IntakeConstants.FEED_MOTOR_POWER);
            else if(gamepad.left_trigger>IntakeConstants.TRIGGER_DEADZONE)
                intake.setPowers(IntakeConstants.INTAKE_MOTOR_POWER,IntakeConstants.FEED_MOTOR_POWER);
            return;
        }
        shooter.updateControl(now,Double.NaN);
        // Manual loading/ejection cancels an active sample instead of corrupting its score.
        boolean reverse=gamepad.left_bumper,load=gamepad.left_trigger>IntakeConstants.TRIGGER_DEADZONE;
        if(reverse || load) {
            if(active()) abort(reverse?"吐球取消本轮，松开后按 A 重测":"进球取消本轮，松开后按 A 重测");
            gate.setOpen(false);
            int direction=reverse?-1:1;
            intake.setPowers(direction*IntakeConstants.INTAKE_MOTOR_POWER,direction*IntakeConstants.FEED_MOTOR_POWER);
            return;
        }
        switch(state) {
            case LOADING:
                stopFeed();
                if(a && shooter.isFlywheelEnabled()) {
                    waitStarted=now; stableSince=Double.NaN; state=State.SETTLING;
                    message="等待飞轮稳定到目标转速";
                }
                break;
            case SETTLING:
                stopFeed();
                double rpm=shooter.getFilteredRpm();
                if(Double.isFinite(rpm) && Math.abs(rpm-session.settings.target)<=ShooterLiveTuningConstants.READY_TOLERANCE_RPM) {
                    if(!Double.isFinite(stableSince)) { stableSince=now; stableCount=0; steadySum=steadySquares=0; }
                    stableCount++; steadySum+=rpm; steadySquares+=rpm*rpm;
                    if(now-stableSince>=ShooterLiveTuningConstants.READY_SECONDS) {
                        baseline=steadySum/stableCount;
                        jitter=Math.sqrt(Math.max(0,steadySquares/stableCount-baseline*baseline));
                        gate.setOpen(true); gateOpened=now; state=State.PREOPEN; message="开挡中";
                    }
                } else stableSince=Double.NaN;
                if(state==State.SETTLING && now-waitStarted>=ShooterLiveTuningConstants.READY_TIMEOUT_SECONDS) {
                    abort("未稳定到速，本轮不射球、不计分");
                    if(!Double.isFinite(rpm) || rpm<100) {
                        if(shooter.isFlywheelEnabled()) shooter.toggleFlywheel();
                        message="编码器或飞轮转速异常，已停机，检查后按 X 恢复";
                    } else {
                        int previous=session.current().index;
                        session.readinessFailure();
                        if(session.current().disqualified!=null) { state=State.RESULTS; shooter.stop(); message="所有候选均不能到速，不生成推荐"; }
                        else if(session.current().index!=previous) { applyCandidate(); message="两次不能到速，已排除该组。补球后按 A 测下一组"; }
                    }
                }
                break;
            case PREOPEN:
                if(now-gateOpened>=GateConstants.PRE_OPEN_SECONDS) {
                    feedStarted=now;
                    metrics=new ShooterTuningSession.Metrics(session.settings,baseline,jitter,now);
                    metrics.sample(now,shooter.getFilteredRpm());
                    intake.setPowers(IntakeConstants.FIRE_INTAKE_MOTOR_POWER,IntakeConstants.FIRE_FEED_MOTOR_POWER);
                    state=State.FIRING; message="真实射球并采样";
                }
                break;
            case FIRING:
                metrics.sample(now,shooter.getFilteredRpm());
                if(now-feedStarted>=session.settings.feedSeconds) { stopFeed(); state=State.RECOVERING; message="停止送料，记录掉速恢复"; }
                break;
            case RECOVERING:
                stopFeed(); metrics.sample(now,shooter.getFilteredRpm());
                if(now-feedStarted>=session.settings.feedSeconds+session.settings.recoverySeconds) {
                    lastResultCandidate=session.current().index;
                    lastResult=metrics.finish(); metrics=null; state=State.LOADING;
                    if(lastResult.valid) {
                        session.accept(lastResult); applyCandidate();
                        message=String.format(java.util.Locale.US,"本轮有效，得分 %.1f；补球按 A%s",lastResult.score,
                                session.balancedVolleys()>=session.settings.minimumVolleys?"，或按 Y 结束选优":"");
                    } else message=lastResult.reason+"；本轮不计分，当前组重测";
                }
                break;
            default: break;
        }
    }
    @Override public void end(boolean interrupted) { stopFeed(); shooter.setPowerOverride(Double.NaN); shooter.stop(); }
    public State getState() { return state; }
    public String getMessage() { return message; }
    public ShooterTuningSession getSession() { return session; }
    public ShooterTuningSession.Result getLastResult() { return lastResult; }
    public int getLastResultCandidate() { return lastResultCandidate; }
    public ShooterTuningSession.Candidate getWinner() { return winner; }
    public boolean wasCopied() { return copied; }
}
