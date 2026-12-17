package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.commands.ShooterLiveTuningCommand;
import org.firstinspires.ftc.teamcode.commands.ShooterTelemetryCommand;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.*;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import java.io.*;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/** Wiring and diagnostics for operator-loaded, real-shot PIDF trials. */
@TeleOp(name = "Shooter Auto Tuner", group = "Quest")
public final class ShooterAutoTuner extends CommandOpMode {
    private Shooter shooter;
    private Intake intake;
    private Gate gate;
    private ShooterLiveTuningCommand tuning;
    private double nextTelemetry;
    private BufferedWriter csv;
    private String csvStatus="";
    private ShooterTuningSession.Result loggedResult;
    private ShooterTuningSession.Candidate loggedWinner;

    @Override public void initialize() {
        telemetry=new MultipleTelemetry(telemetry,FtcDashboard.getInstance().getTelemetry());
        shooter=new Shooter(hardwareMap);
        shooter.stop();
        intake=new Intake(hardwareMap);
        gate=new Gate(hardwareMap);
        new Turret(hardwareMap); // Fixed center: aim the robot manually before starting a trial.
        telemetry.addLine("真实射球自动调参：每轮装相同数量，建议四颗；云台固定中位，请手动摆车瞄准");
        telemetry.addLine("START 后 LT 进球 / LB 吐球 / A 射一轮 / B 取消 / X 飞轮开关 / Y 结束选优");
        telemetry.addLine("Dashboard Config: ShooterLiveTuningConstants，基准 P / F 用 ShooterDashboardConstants（仅 INIT 修改，START 时锁定）");
        telemetry.addData("测试 RPM / 基准 P / F","%.0f / %.6f / %.6f",ShooterLiveTuningConstants.TARGET_RPM,
                ShooterDashboardConstants.P,ShooterDashboardConstants.F);
        telemetry.addLine("五组参数，每组至少两轮有效实弹；可继续多轮，按 Y 后 A 导入 Dashboard 参数（所有程序都会用）");
        telemetry.update();
    }
    @Override public void runOpMode() throws InterruptedException {
        reset();
        try {
            initialize();
            waitForStart();
            if(isStopRequested()) return;
            ShooterTuningSession.Settings settings;
            try { settings=ShooterTuningSession.Settings.capture(); }
            catch(IllegalArgumentException error) {
                while(opModeIsActive()) {
                    telemetry.addData("调参配置无效",error.getMessage()); telemetry.update(); sleep(100);
                }
                return;
            }
            tuning=new ShooterLiveTuningCommand(shooter,intake,gate,gamepad1,this::getRuntime,settings);
            openCsv();
            schedule(tuning);
            while(opModeIsActive()) { run(); sleep(ShooterLiveTuningConstants.LOOP_SLEEP_MS); }
        } finally {
            if(tuning!=null) tuning.cancel();
            if(intake!=null) intake.stop();
            if(gate!=null) gate.setOpen(false);
            if(shooter!=null) { shooter.setPowerOverride(Double.NaN); shooter.stop(); }
            closeCsv(); reset();
        }
    }
    @Override public void run() {
        super.run();
        if(tuning==null || getRuntime()<nextTelemetry) return;
        double now=getRuntime();
        nextTelemetry=now+ShooterLiveTuningConstants.TELEMETRY_SECONDS;
        ShooterTuningSession session=tuning.getSession();
        ShooterTuningSession.Candidate candidate=session.current();
        boolean results=tuning.getState()==ShooterLiveTuningCommand.State.RESULTS;
        double target=results || !shooter.isFlywheelEnabled()?0:session.settings.target;
        telemetry.addData("状态",tuning.getState());
        telemetry.addLine(tuning.getMessage());
        telemetry.addLine("LT 进球 | LB 吐球 | A 射一轮 | B 取消/继续 | X 飞轮 | Y 结束");
        telemetry.addData("本轮候选 / 比较轮次","%d/5 %s / 第%d轮",candidate.index+1,candidate.name,session.cycle());
        telemetry.addData("有效均衡轮数 / 最少轮数","%d / %d",session.balancedVolleys(),session.settings.minimumVolleys);
        telemetry.addData("目标 / 实际 RPM","%.0f / %.0f",target,shooter.getFilteredRpm());
        telemetry.addData("飞轮 / 球挡","%s / %s",shooter.isFlywheelEnabled()&&!results?"开启":"关闭",gate.isOpen()?"开":"关");
        for(ShooterTuningSession.Candidate c:session.candidates()) telemetry.addLine(c.summary(c.count()));
        ShooterTuningSession.Result last=tuning.getLastResult();
        if(last!=null) telemetry.addData("上一轮", "%s | 最低 %.0f RPM | 得分 %.1f",last.reason,last.lowest,last.score);
        ShooterTuningSession.Candidate winner=tuning.getWinner();
        if(winner!=null) telemetry.addData("推荐","%s: P %.6f I 0 D 0 F %.6f",winner.name,winner.p,winner.f);
        telemetry.addData("CSV",csvStatus);
        telemetry.update();
        TelemetryPacket packet=new TelemetryPacket();
        packet.put("TargetRPM",target); packet.put("RPM",shooter.getFilteredRpm());
        ShooterTelemetryCommand.addPort01Encoder(packet, shooter);
        packet.put("RawRPM",shooter.getLastRawRpm()); packet.put("ErrorRPM",target-shooter.getFilteredRpm());
        packet.put(ShooterConstants.GRAPH_AXIS_MIN_KEY,ShooterConstants.GRAPH_AXIS_MIN_RPM);
        packet.put(ShooterConstants.GRAPH_AXIS_MAX_KEY,ShooterConstants.GRAPH_AXIS_MAX_RPM);
        packet.put("Output",shooter.getPower()); packet.put("TunerStage",tuning.getState()+": "+tuning.getMessage());
        packet.put("CandidateIndex",candidate.index+1); packet.put("ComparisonCycle",session.cycle());
        packet.put("CandidateP",candidate.p); packet.put("CandidateF",candidate.f);
        packet.put("BalancedVolleys",session.balancedVolleys()); packet.put("CopiedToDashboard",tuning.wasCopied()?1:0);
        if(last!=null && last.valid) { packet.put("LastVolleyScore",last.score); packet.put("LastVolleyMinRPM",last.lowest); }
        if(winner!=null) { packet.put("RecommendedP",winner.p); packet.put("RecommendedI",0); packet.put("RecommendedD",0); packet.put("RecommendedF",winner.f); }
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
        writeCsv(now,candidate,last);
    }
    private void openCsv() {
        try {
            File folder=new File(AppUtil.ROOT_FOLDER,"ShooterAutoTuner");
            if(!folder.isDirectory()&&!folder.mkdirs()) throw new IOException("Cannot create "+folder);
            File file=new File(folder,"real-shots-"+new SimpleDateFormat("yyyyMMdd-HHmmss-SSS",Locale.US).format(new Date())+".csv");
            csv=new BufferedWriter(new FileWriter(file),65536); csvStatus=file.getAbsolutePath();
            csv.write("t_s,state,candidate,p,f,target_rpm,raw_rpm,filtered_rpm,output\n");
        } catch(IOException error) { csvStatus="日志不可用："+error.getMessage(); }
    }
    private void writeCsv(double now,ShooterTuningSession.Candidate candidate,ShooterTuningSession.Result result) {
        if(csv==null) return;
        try {
            csv.write(String.format(Locale.US,"%.3f,%s,%d,%.8f,%.8f,%.0f,%.1f,%.1f,%.4f%n",now,tuning.getState(),
                    candidate.index+1,candidate.p,candidate.f,tuning.getSession().settings.target,
                    shooter.getLastRawRpm(),shooter.getFilteredRpm(),shooter.getPower()));
            ShooterTuningSession.Candidate winner=tuning.getWinner();
            if(winner==null) loggedWinner=null;
            else if(winner!=loggedWinner) {
                loggedWinner=winner;
                csv.write(String.format(Locale.US,"# recommended candidate=%d p=%.8f i=0 d=0 f=%.8f balanced_volleys=%d%n",
                        winner.index+1,winner.p,winner.f,tuning.getSession().balancedVolleys()));
                csv.flush();
            }
            if(result!=null&&result!=loggedResult) {
                loggedResult=result;
                csv.write(String.format(Locale.US,"# volley candidate=%d valid=%b reason=%s score=%.2f feed_error=%.2f recovery_error=%.2f overshoot=%.2f recovery_s=%.3f min_rpm=%.1f%n",
                        tuning.getLastResultCandidate()+1,result.valid,result.reason,result.score,result.feedError,result.recoveryError,
                        result.overshoot,result.recoveryTime,result.lowest));
                csv.flush();
            }
        } catch(IOException error) { csvStatus="日志失败："+error.getMessage(); closeCsv(); }
    }
    private void closeCsv() {
        if(csv!=null) { try { csv.close(); } catch(IOException ignored) { } csv=null; }
    }
}
