package org.firstinspires.ftc.teamcode.tests;
import java.lang.reflect.*;
import java.util.*;
import com.qualcomm.robotcore.hardware.*;
import com.acmerobotics.dashboard.FtcDashboard;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.ShooterDashboardCommand;
import org.firstinspires.ftc.teamcode.commands.ShooterLiveTuningCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.shooter.*;

public final class ShooterTuningCheck {
 static int checks;static double time;
 static void ok(boolean condition,String message){checks++;if(!condition)throw new AssertionError(message);}
 static void close(double a,double b,String message){ok(Double.isFinite(a)&&Math.abs(a-b)<1e-6,message+": "+a+" != "+b);}
 static class Motor implements InvocationHandler {
  double rpm=1000,power;DcMotor.RunMode mode;
  DcMotorEx proxy(){return (DcMotorEx)Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),new Class<?>[]{DcMotorEx.class},this);}
  public Object invoke(Object obj,Method m,Object[] a){
   switch(m.getName()){
    case "getVelocity":return rpm*ShooterConstants.TICKS_PER_REVOLUTION/60;
    case "setPower":power=(Double)a[0];return null;
    case "setMode":mode=(DcMotor.RunMode)a[0];return null;
    default:return null;
   }
  }
 }
 static void set(Object o,String name,Object value)throws Exception{Field f=o.getClass().getDeclaredField(name);f.setAccessible(true);f.set(o,value);}
 static ShooterTuningSession.Settings settings(){return new ShooterTuningSession.Settings(2000,.001,.0002,.2,.5,2,60,80);}
 static ShooterTuningSession.Result measured(ShooterTuningSession.Settings settings,double depth,double overshoot){
  ShooterTuningSession.Metrics metrics=new ShooterTuningSession.Metrics(settings,settings.target,0,0);
  for(int i=0;i<=35;i++){
   double t=i*.02,rpm=settings.target;
   if(t>=.04&&t<=.16)rpm-=depth;
   if(i==13)rpm+=overshoot;
   metrics.sample(t,rpm);
  }
  return metrics.finish();
 }
 static class Rig {
  Motor encoder=new Motor(),follower=new Motor();Gamepad gp=new Gamepad();
  Shooter shooter;Intake intake;Gate gate;ShooterLiveTuningCommand command;
  Rig(){
   time=0;encoder.rpm=2000;
   Map<String,Object> devices=new HashMap<>();devices.put("00",encoder.proxy());devices.put("01",follower.proxy());
   devices.put("03",new Motor().proxy());devices.put("02",new Motor().proxy());
   for(String name:new String[]{"s0","s00","s1"}) devices.put(name,servo());
   HardwareMap hw=new HardwareMap(devices);shooter=new Shooter(hw);intake=new Intake(hw);gate=new Gate(hw);
   command=new ShooterLiveTuningCommand(shooter,intake,gate,gp,()->time,settings());command.initialize();
  }
  void tick(double rpm){encoder.rpm=rpm;time+=.02;command.execute();}
  void pressA(){gp.a=false;tick(2000);gp.a=true;tick(2000);gp.a=false;}
  void until(ShooterLiveTuningCommand.State state){for(int i=0;i<100&&command.getState()!=state;i++)tick(2000);ok(command.getState()==state,"state reaches "+state);}
  void volley(double depth){
   pressA();until(ShooterLiveTuningCommand.State.FIRING);
   int feed=0;
   for(int i=0;i<100&&command.getState()!=ShooterLiveTuningCommand.State.LOADING;i++){
    double rpm=command.getState()==ShooterLiveTuningCommand.State.FIRING&&feed++<4?2000-depth:2000;
    tick(rpm);
   }
   ok(command.getState()==ShooterLiveTuningCommand.State.LOADING,"round finishes for manual reload");
  }
 }
 static Servo servo(){return (Servo)Proxy.newProxyInstance(Servo.class.getClassLoader(),new Class<?>[]{Servo.class},(o,m,a)->null);}
 public static void main(String[]args)throws Exception{
  Motor encoder=new Motor(),follower=new Motor();Shooter shooter=new Shooter(new HardwareMap(Map.of("00",encoder.proxy(),"01",follower.proxy())));
  ok(encoder.mode==DcMotor.RunMode.RUN_WITHOUT_ENCODER,"uses software encoder-feedback PIDF");
  ShooterDashboardConstants.TARGET_RPM=2000;ShooterDashboardConstants.P=0;ShooterDashboardConstants.I=0;ShooterDashboardConstants.D=0;ShooterDashboardConstants.F=.0001;
  ShooterDashboardCommand command=new ShooterDashboardCommand(shooter,()->time);command.initialize();time=.02;command.execute();close(shooter.getPower(),.2,"Dashboard F drives actual output");close(follower.power,.2,"actual follower motor power");close(encoder.power,-.2,"actual encoder motor opposite power");
  ShooterDashboardConstants.F=.0002;time=.04;command.execute();close(follower.power,.4,"changing Dashboard F changes motor power next loop");
  ShooterDashboardConstants.P=.0001;time=.06;command.execute();close(follower.power,.5,"changing Dashboard P changes motor power next loop");
  ShooterDashboardConstants.I=.001;time=.08;command.execute();double firstIntegral=follower.power;time=.10;command.execute();ok(follower.power>firstIntegral,"unchanged live I accumulates feedback rather than resetting every loop");
  ShooterDashboardConstants.P=0;ShooterDashboardConstants.I=0;ShooterDashboardConstants.D=.00001;encoder.rpm=1100;time=.12;command.execute();close(follower.power,.38,"Dashboard D differentiates encoder feedback");
  ShooterDashboardConstants.P=Double.NaN;time=.14;command.execute();ok(!command.isConfigurationValid(),"invalid dashboard gain rejected");ok(Double.isFinite(follower.power),"rejected parameters never send NaN to motor");
  shooter.toggleFlywheel();time=.16;command.execute();close(follower.power,0,"flywheel off overrides dashboard PIDF");command.end(false);close(encoder.power,0,"cancel stops flywheel");


  ShooterTuningSession.Settings cfg=settings();
  ShooterTuningSession.Result valid=measured(cfg,100,0),empty=measured(cfg,0,0),high=measured(cfg,100,81);
  ok(valid.valid,"real load drop produces valid round");ok(!empty.valid,"empty firing does not count");ok(high.valid&&high.overshoot>80,"excess overshoot remains measured but cannot win");
  ShooterTuningSession.Metrics broken=new ShooterTuningSession.Metrics(cfg,2000,0,0);broken.sample(.3,1800);ok(!broken.finish().valid,"sample gap invalidates round");
  broken=new ShooterTuningSession.Metrics(cfg,2000,0,0);broken.sample(.02,Double.NaN);ok(!broken.finish().valid,"nonfinite RPM invalidates round");
  boolean rejected=false;try{new ShooterTuningSession.Settings(Double.NaN,.001,.0002,.2,.5,2,60,80);}catch(IllegalArgumentException e){rejected=true;}ok(rejected,"invalid INIT configuration rejected");
  ShooterTuningSession session=new ShooterTuningSession(cfg);
  int[] order={0,1,2,3,4,4,3,2,1,0};
  for(int i=0;i<10;i++){
   ok(session.current().index==order[i],"forward/reverse candidate order "+i);
   double depth=session.current().index==2?60:100;
   session.accept(measured(cfg,depth,0));
   if(i<9)ok(session.best()==null,"cannot select before balanced minimum rounds");
  }
  ok(session.balancedVolleys()==2,"each candidate has two comparable real volleys");ok(session.best().index==2,"measured recovery winner selected");
  session.accept(measured(cfg,500,0));ok(session.balancedVolleys()==2&&session.best().index==2,"extra unmatched round cannot bias comparison");
  session=new ShooterTuningSession(cfg);for(int i=0;i<10;i++)session.accept(measured(cfg,session.current().index==0?100:99,0));ok(session.best().index==0,"less than five percent improvement keeps baseline");
  session=new ShooterTuningSession(cfg);for(int i=0;i<10;i++)session.accept(high);ok(session.best()==null,"all over-limit candidates produce no recommendation");
  session=new ShooterTuningSession(cfg);session.readinessFailure();ok(session.current().index==0,"one readiness failure can retry");session.readinessFailure();ok(session.current().index==1&&session.candidates().get(0).disqualified!=null,"two readiness failures exclude candidate");

  Rig r=new Rig();r.gp.y=true;r.tick(2000);ok(r.command.getState()==ShooterLiveTuningCommand.State.LOADING&&r.command.getWinner()==null,"Y cannot recommend from unbalanced or missing data");r.gp.y=false;
  r.gp.left_trigger=1;r.tick(2000);close(r.intake.getIntakePower(),1,"LT loads real intake");close(r.intake.getFeedPower(),.8,"LT loads channel");ok(!r.gate.isOpen(),"loading keeps gate closed");
  r.gp.left_bumper=true;r.tick(2000);close(r.intake.getIntakePower(),-1,"LB wins simultaneous LT to eject");close(r.intake.getFeedPower(),-.8,"ejection reverses channel");r.gp.left_trigger=0;r.gp.left_bumper=false;r.tick(2000);close(r.intake.getFeedPower(),0,"release stops loading");
  r.pressA();ok(r.command.getState()==ShooterLiveTuningCommand.State.SETTLING&&!r.gate.isOpen(),"A waits for measured stable RPM");r.until(ShooterLiveTuningCommand.State.PREOPEN);ok(r.gate.isOpen(),"gate opens after ready hold");close(r.intake.getFeedPower(),0,"no feed before gate has opened");
  for(int i=0;i<4;i++)r.tick(2000);close(r.intake.getFeedPower(),0,"mechanical 100ms gate delay retained");r.until(ShooterLiveTuningCommand.State.FIRING);close(r.intake.getIntakePower(),.6,"real firing intake power");close(r.intake.getFeedPower(),.8,"real firing channel power");
  r.gp.left_bumper=true;r.tick(1800);ok(r.command.getState()==ShooterLiveTuningCommand.State.LOADING&&!r.gate.isOpen(),"LB cancels active round and closes gate");close(r.intake.getFeedPower(),-.8,"LB ejects immediately after cancellation");ok(r.command.getSession().current().count()==0,"cancelled round cannot count");r.gp.left_bumper=false;r.tick(2000);
  r.volley(0);ok(r.command.getLastResult()!=null&&!r.command.getLastResult().valid,"empty real firing rejected");ok(r.command.getSession().current().index==0&&r.command.getSession().current().count()==0,"empty round retries current candidate");
  for(int i=0;i<10;i++){int index=r.command.getSession().current().index;r.volley(index==2?100:180);ok(r.command.getLastResult().valid,"loaded real volley accepted "+i);}
  ok(r.command.getSession().balancedVolleys()==2,"ten loaded volleys form balanced two-cycle comparison");ok(r.command.getState()==ShooterLiveTuningCommand.State.LOADING&&!r.gate.isOpen(),"completed volley never automatically fires next group");close(r.intake.getFeedPower(),0,"manual reload gap has no feed");
  r.gp.y=true;r.tick(2000);ok(r.command.getState()==ShooterLiveTuningCommand.State.RESULTS&&r.command.getWinner().index==2,"Y selects winner from measured real volleys");close(r.follower.power,0,"result screen stops flywheel");
  double beforeCoast=r.shooter.getFilteredRpm();r.tick(1500);ok(r.shooter.getFilteredRpm()<beforeCoast,"result graphs continue measuring real coasting speed");close(r.follower.power,0,"measuring coasting never pulses flywheel power");
  r.gp.left_trigger=1;r.tick(1500);close(r.intake.getFeedPower(),.8,"LT still permits loading at result screen");ok(!r.gate.isOpen(),"result-screen loading keeps gate closed");r.gp.left_trigger=0;
  double originalP=ShooterConstants.KP,originalF=ShooterConstants.KF;r.gp.a=true;r.tick(2000);ok(r.command.wasCopied(),"A imports selected result only after Y");close(ShooterDashboardConstants.P,.00125,"winning measured P exported to Dashboard test");close(ShooterDashboardConstants.F,.0002,"winning F exported to Dashboard test");close(ShooterConstants.KP,originalP,"competition P unchanged");close(ShooterConstants.KF,originalF,"competition F unchanged");
  r.gp.a=false;r.gp.y=false;r.gp.b=true;r.tick(2000);ok(r.command.getState()==ShooterLiveTuningCommand.State.LOADING&&r.command.getWinner()==null,"B resumes additional real-ball testing without stale winner");r.gp.b=false;
  r.pressA();r.until(ShooterLiveTuningCommand.State.FIRING);r.gp.x=true;r.tick(1800);ok(!r.shooter.isFlywheelEnabled()&&!r.gate.isOpen(),"X pauses and cancels firing");close(r.follower.power,0,"X immediately stops flywheel");close(r.intake.getFeedPower(),0,"X immediately stops feeding");
  r.gp.x=false;r.tick(2000);r.gp.x=true;r.tick(2000);ok(r.shooter.isFlywheelEnabled()&&r.command.getState()==ShooterLiveTuningCommand.State.LOADING,"X resumes without automatically shooting");r.gp.x=false;
  r.pressA();r.until(ShooterLiveTuningCommand.State.FIRING);r.command.end(true);close(r.follower.power,0,"STOP cancels real flywheel");close(r.intake.getFeedPower(),0,"STOP cancels real feeder");ok(!r.gate.isOpen(),"STOP closes gate");
  r=new Rig();r.gp.a=true;r.command.initialize();r.tick(2000);ok(r.command.getState()==ShooterLiveTuningCommand.State.LOADING,"holding A through START does not fire");
  System.out.println("Passed "+checks+" shooter checks: live PIDF motor effects, actual loading/ejection/firing state machine, invalid volleys, repeated balanced trials, selection, cancellation, stopping and Dashboard-only result import.");
 }
}
