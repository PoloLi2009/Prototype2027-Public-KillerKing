package org.firstinspires.ftc.teamcode.tests;
import java.lang.reflect.*;
import java.util.*;
import com.qualcomm.robotcore.hardware.*;
import com.acmerobotics.dashboard.DashboardCore;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.reflection.ReflectionConfig;
import com.acmerobotics.dashboard.config.variable.CustomVariable;
import com.acmerobotics.dashboard.message.Message;
import com.acmerobotics.dashboard.message.redux.SaveConfig;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.FeedCommand;
import org.firstinspires.ftc.teamcode.commands.ShooterCommand;
import org.firstinspires.ftc.teamcode.commands.ShooterTelemetryCommand;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import org.firstinspires.ftc.teamcode.commands.ShooterDashboardCommand;
import org.firstinspires.ftc.teamcode.commands.ShooterLiveTuningCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.gate.GateConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.*;

public final class ShooterTuningCheck {
 static int checks;static double time;
 static void ok(boolean condition,String message){checks++;if(!condition)throw new AssertionError(message);}
 static void close(double a,double b,String message){ok(Double.isFinite(a)&&Math.abs(a-b)<1e-6,message+": "+a+" != "+b);}
 static class Motor implements InvocationHandler {
  double rpm=1000,power,maxAbsPower;DcMotor.RunMode mode;
  DcMotorEx proxy(){return (DcMotorEx)Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),new Class<?>[]{DcMotorEx.class},this);}
  public Object invoke(Object obj,Method m,Object[] a){
   switch(m.getName()){
    case "getVelocity":return rpm*ShooterConstants.TICKS_PER_REVOLUTION/60;
    case "setPower":power=(Double)a[0];maxAbsPower=Math.max(maxAbsPower,Math.abs(power));return null;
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
 /** The message the Dashboard page sends on Enter, through the Dashboard's own parser and @Config reflection. */
 static void webEdit(String name,String value){
  CustomVariable root=new CustomVariable();root.putVariable("ShooterDashboardConstants",ReflectionConfig.createVariableFromClass(ShooterDashboardConstants.class));
  Message message=DashboardCore.GSON.fromJson("{\"type\":\"SAVE_CONFIG\",\"configDiff\":{\"__type\":\"custom\",\"__value\":{\"ShooterDashboardConstants\":{\"__type\":\"custom\",\"__value\":{\""+name+"\":{\"__type\":\"double\",\"__value\":"+value+"}}}}}}",Message.class);
  root.update(((SaveConfig)message).getConfigDiff());
 }
 /** What Shooter puts on the Driver Station under "P / I / D / F". */
 static String phoneGains(Shooter shooter){
  String[] shown={null};
  shooter.addTelemetry((Telemetry)Proxy.newProxyInstance(Telemetry.class.getClassLoader(),new Class<?>[]{Telemetry.class},(o,m,a)->{
   if(m.getName().equals("addData")&&a[0].equals("P / I / D / F"))shown[0]=String.format(Locale.US,(String)a[1],(Object[])a[2]);return null;}));
  return shown[0];
 }
 static double distanceRpm(Shooter shooter,double cm){time+=.02;shooter.updateControl(time,cm);return shooter.getRequestedRpm();}
 /** Exact raw points, linear interpolation, endpoint clamping and rejection of invalid tables. */
 static void distanceTableCheck(){
  Shooter shooter=new Rig().shooter;shooter.setTargetRpm(3375);shooter.toggleDistanceRpm();
  double[][] shots=Arrays.stream(ShooterConstants.shotPoints).map(double[]::clone).toArray(double[][]::new);
  ok(shots.length>=2,"RPM table supports interpolation");
  close(XpjShooterTuner.lowTestRpm,3300,"autotuner low target");
  close(XpjShooterTuner.highTestRpm,4000,"autotuner high target");
  for(double[] shot:shots)close(distanceRpm(shooter,shot[0]),shot[1],"raw shooting point at "+shot[0]);
  ok(shooter.getPower()>0,"valid table drives stationary flywheel");
  for(int i=1;i<shots.length;i++)close(distanceRpm(shooter,(shots[i-1][0]+shots[i][0])/2),
    (shots[i-1][1]+shots[i][1])/2,"linear interpolation on segment "+i);
  close(distanceRpm(shooter,60),shots[0][1],"below measured range holds first point");
  close(distanceRpm(shooter,250),shots[shots.length-1][1],"above measured range holds last point");
  double plain=distanceRpm(shooter,140);
  ok(shooter.getPower()>0,"valid eight-point table enables match distance-mode flywheel power");
  shooter.adjustRpm(1);
  close(distanceRpm(shooter,140),plain+ShooterConstants.RPM_STEP,"trim is added to the table");
  shooter.adjustRpm(-1);double lastValid=distanceRpm(shooter,140);close(distanceRpm(shooter,Double.NaN),lastValid,"lost distance holds last table value");
  for(double x:new double[]{0,100})for(double y:new double[]{40,72,110}){
   time+=.02;shooter.updateControl(time,140,x,y);close(shooter.getRequestedRpm(),plain,"table has no far-X or fixed-Y RPM override");
  }
  double[][] saved=ShooterConstants.shotPoints;
  try {
   ShooterConstants.shotPoints=new double[][]{{80,3300},{100,3400}};
   close(distanceRpm(shooter,90),3350,"two-point table interpolates");
   for(int defect=0;defect<6;defect++){
    double[][] invalid={{80,3300},{100,3400},{120,3500}};
    if(defect==0)invalid=Arrays.copyOf(invalid,1);
    if(defect==1)invalid[2][0]=invalid[1][0];
    if(defect==2)invalid[2][1]=Double.NaN;
    if(defect==3)invalid[2]=null;
    if(defect==4)invalid[2][1]=7000;
    if(defect==5)invalid=null;
    ShooterConstants.shotPoints=invalid;
    time+=.02;shooter.updateControl(time,140);
    close(shooter.getPower(),0,"invalid table stops flywheel: "+defect);
   }
  } finally {ShooterConstants.shotPoints=saved;}
  close(distanceRpm(shooter,140),plain,"corrected table resumes distance control");
 }
 static void targetShapingCheck(){
  DistanceRpmTarget target=new DistanceRpmTarget();target.reset(3400);
  for(int i=0;i<100;i++)close(target.update(3400+(i%2==0?3:-3),.02),3400,"small target noise ignored");
  double previous=3400;
  for(int i=0;i<150;i++){double current=target.update(3550,.02);ok(current>=previous-1e-8&&current<=3550,"rising filtered target is monotonic without overshoot");previous=current;}
  ok(Math.abs(previous-3550)<8.1,"large change converges within target hysteresis");
  for(int i=0;i<150;i++){double current=target.update(3425,.02);ok(current<=previous+1e-8&&current>=3425,"falling filtered target is monotonic without overshoot");previous=current;}
  ok(Math.abs(previous-3425)<8.1,"falling target reaches requested range");
  target.reset(3400);ok(target.update(3550,.02)>3406,"rise no longer has a 300 RPM/s cap");
  target.reset(3550);ok(target.update(3400,.02)<3546,"fall no longer has a 200 RPM/s cap");
  target.reset(3400);close(target.update(5000,5),3400+5/(.2+5)*1600,"filter uses true elapsed time without a capped time step");
  double held=target.update(Double.NaN,.02);close(target.update(3000,0),held,"zero interval holds target");close(target.update(3000,-1),held,"reversed time holds target");
  Shooter shooter=new Rig().shooter;shooter.setTargetRpm(3375);shooter.toggleDistanceRpm();double before=shooter.getTargetRpm();time+=.02;shooter.updateControl(time,158);
  ok(shooter.getTargetRpm()-before>6,"actual PID target no longer has distance slew limit");ok(shooter.getRequestedRpm()>shooter.getTargetRpm(),"Dashboard distinguishes requested curve from applied target");
  double raw=shooter.getRequestedRpm();for(int i=0;i<50;i++){time+=.02;shooter.updateControl(time,Double.NaN);close(shooter.getRequestedRpm(),raw,"invalid distance does not switch to fixed target");}
  before=shooter.getTargetRpm();shooter.adjustRpm(1);close(shooter.getTargetRpm(),before+25,"explicit manual trim remains immediate");
  shooter.toggleDistanceRpm();shooter.setTargetRpm(2500);time+=.02;shooter.updateControl(time,158);close(shooter.getTargetRpm(),2500,"fixed and autonomous targets bypass shaping");
  shooter.toggleFlywheel();time+=.02;shooter.updateControl(time,158);close(shooter.getPower(),0,"off still stops motor immediately");
 }
 static void feedShotCountCheck(){
  Motor encoder=new Motor(),follower=new Motor();
  Shooter shooter=new Shooter(new HardwareMap(Map.of("00",encoder.proxy(),"01",follower.proxy())));
  shooter.setTargetRpm(3175);
  shooter.startControl(0);
  double[] now={0};
  java.util.function.DoubleConsumer sample=rpm->{
   encoder.rpm=rpm;now[0]+=.02;shooter.updateControl(now[0],Double.NaN);
  };
  sample.accept(3175);sample.accept(2900);
  shooter.beginFeedShotCount();
  for(int i=0;i<16;i++)sample.accept(3175+(i%2==0?25:-25));
  ok(shooter.getFeedShotCount()==0,"ignore pre-feed dip and unloaded ripple");
  for(int n=1;n<=4;n++){
   sample.accept(2900);sample.accept(2875);
   ok(shooter.getFeedShotCount()==n-1,"wait for recovery before declaring ball out");
   sample.accept(3175);
   ok(shooter.getFeedShotCount()==n,"count distinct ball recovery "+n);
   for(int i=0;i<6;i++)sample.accept(3175);
  }
  shooter.endFeedShotCount();
  sample.accept(2900);sample.accept(3175);
  ok(shooter.getFeedShotCount()==4,"ignore post-feed load");
  shooter.beginFeedShotCount();
  ok(shooter.getFeedShotCount()==0,"new feed clears previous volley");
  sample.accept(2900);sample.accept(3175);sample.accept(2750);sample.accept(3175);
  ok(shooter.getFeedShotCount()==1,"reject a second trough only 40 ms later");
  shooter.endFeedShotCount();
 }
 static void port01EncoderCheck() throws Exception {
  Motor encoder=new Motor(),follower=new Motor();encoder.rpm=1000;follower.rpm=1800;
  Shooter shooter=new Shooter(new HardwareMap(Map.of("00",encoder.proxy(),"01",follower.proxy())));
  encoder.power=-.2;follower.power=.2;
  Field data=TelemetryPacket.class.getDeclaredField("data");data.setAccessible(true);
  for(int sign:new int[]{1,-1}){
   follower.rpm=sign*1800;
   TelemetryPacket packet=new TelemetryPacket();ShooterTelemetryCommand.addPort01Encoder(packet,shooter);
   Map<?,?> values=(Map<?,?>)data.get(packet);
   close(Double.parseDouble(values.get("01 motor encoder").toString()),sign*840,"01 graph reads signed ticks from follower encoder");
   close(Double.parseDouble(values.get("01 motor encoder RPM").toString()),sign*840*60/ShooterConstants.PORT01_ENCODER_TICKS_PER_REVOLUTION,"01 RPM uses its independent conversion");
   close(shooter.readRawRpm(),1000,"01 diagnostic cannot replace 00 feedback");
   close(encoder.power,-.2,"01 display does not write 00 power");close(follower.power,.2,"01 display does not write 01 power");
  }
 }
 static void webEditCheck(){
  ShooterDashboardConstants.P=0;ShooterDashboardConstants.I=0;ShooterDashboardConstants.D=0;ShooterDashboardConstants.F=.0001;
  Motor follower=new Motor();double start=time;Shooter shooter=new Shooter(new HardwareMap(Map.of("00",new Motor().proxy(),"01",follower.proxy())));shooter.setTargetRpm(2000);
  ok("0.000000 / 0.000000 / 0.000000 / 0.000100".equals(phoneGains(shooter)),"phone shows the gains in INIT");
  webEdit("F","0.0002");ok("0.000000 / 0.000000 / 0.000000 / 0.000200".equals(phoneGains(shooter)),"phone follows a web edit during INIT: "+phoneGains(shooter));
  ShooterCommand command=new ShooterCommand(shooter,()->time,()->Double.NaN);command.initialize();time+=.02;command.execute();close(follower.power,.4,"INIT web edit is used after START");
  webEdit("F","0.0003");time+=.02;command.execute();close(follower.power,.6,"web F edit changes motor power while running");ok(phoneGains(shooter).endsWith("/ 0.000300"),"phone follows the web F edit");
  webEdit("P","0.0001");time+=.02;command.execute();close(follower.power,.7,"web P edit changes motor power while running");ok("0.000100 / 0.000000 / 0.000000 / 0.000300".equals(phoneGains(shooter)),"phone follows the web P edit");
  time=start;
 }
 static class ManualPid extends ShooterPID {
  @Override public double getRuntime(){return ShooterTuningCheck.time;}
 }
 static void gateTimingCheck(){
  Rig r=new Rig();
  boolean[] locked={false};
  double[] selected={0};
  FeedCommand feed=new FeedCommand(r.intake,r.gate,r.gp,()->time,()->locked[0]);
  feed.enableGateTimingTest(()->selected[0]);
  feed.initialize();
  for(double delay:new double[]{GateConstants.PRE_OPEN_SECONDS,.4,.1}){
   selected[0]=delay;
   r.gp.left_trigger=1;feed.execute();
   ok(!r.gate.isOpen() && r.intake.getFeedPower()>0,"loading with gate closed");
   r.gp.right_trigger=1;feed.execute();
   ok(r.gate.isOpen() && !feed.isFeedingShot(),"RT opens before feeding");
   close(r.intake.getFeedPower(),0,"LT to RT stops transit");
   close(r.intake.getIntakePower(),0,"LT to RT stops intake");
   r.gp.left_trigger=0;selected[0]=.01;
   time+=delay-.001;feed.execute();
   ok(!feed.isFeedingShot() && r.intake.getFeedPower()==0,"delay latched until next RT");
   time+=.002;feed.execute();
   ok(feed.isFeedingShot(),"full delay then feed");
   close(r.intake.getFeedPower(),IntakeConstants.FIRE_FEED_MOTOR_POWER,"same transit power");
   time+=.5;feed.execute();
   close(feed.getLastGateDelaySeconds(),delay+.001,"hold RT does not restart timer");
   r.gp.right_trigger=0;feed.execute();
   ok(!r.gate.isOpen() && !feed.isFeedingShot() && r.intake.getFeedPower()==0,"reset between trials");
  }
  selected[0]=.4;r.gp.right_trigger=1;feed.execute();
  time+=.1;r.gp.right_trigger=0;feed.execute();
  time+=.5;feed.execute();
  ok(!r.gate.isOpen() && r.intake.getFeedPower()==0 && Double.isNaN(feed.getLastGateDelaySeconds()),"early release cancels feed");
  r.gp.right_trigger=1;feed.execute();locked[0]=true;feed.execute();
  locked[0]=false;time+=.6;feed.execute();
  ok(!r.gate.isOpen() && r.intake.getFeedPower()==0,"unlock requires fresh RT");
  r.gp.right_trigger=0;feed.execute();r.gp.right_trigger=1;feed.execute();feed.end(true);
  ok(!r.gate.isOpen() && r.intake.getFeedPower()==0,"interruption closes test gate");
 }
 static void manualPidCheck(){
  close(IntakeConstants.FIRE_FEED_MOTOR_POWER,.80,"RT: slower transit");
  close(IntakeConstants.FIRE_INTAKE_MOTOR_POWER,.90,"RT: intake unchanged");
  close(IntakeConstants.AUTO_FIRE_FEED_MOTOR_POWER,.65,"auto transit unchanged");
  close(IntakeConstants.FEED_MOTOR_POWER,.80,"LT: pickup transit unchanged");
  double[] saved={ShooterDashboardConstants.P,ShooterDashboardConstants.I,ShooterDashboardConstants.D,ShooterDashboardConstants.F,ShooterDashboardConstants.TARGET_RPM};
  ManualPid op=new ManualPid();
  Motor encoder=new Motor(),follower=new Motor(),intake=new Motor(),feed=new Motor();
  Map<String,Object> devices=new HashMap<>();devices.put("00",encoder.proxy());devices.put("01",follower.proxy());devices.put("03",intake.proxy());devices.put("02",feed.proxy());
  for(String name:new String[]{"0","1","2","3"})devices.put(name,new Motor().proxy());
  for(String name:new String[]{"s0","s00","s1","s2","s01"})devices.put(name,servo());
  devices.put("imu",Proxy.newProxyInstance(IMU.class.getClassLoader(),new Class<?>[]{IMU.class},(o,m,a)->{
   if(m.getName().equals("initialize"))return true;
   if(m.getName().equals("getRobotYawPitchRollAngles"))return new org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES,0,0,0,0);
   return null;
  }));
  op.hardwareMap=new HardwareMap(devices);op.gamepad1=new Gamepad();
  op.telemetry=(Telemetry)Proxy.newProxyInstance(Telemetry.class.getClassLoader(),new Class<?>[]{Telemetry.class},(o,m,a)->m.getReturnType()==boolean.class?false:null);
  try {
   time=0;ShooterDashboardConstants.P=0;ShooterDashboardConstants.I=0;ShooterDashboardConstants.D=0;ShooterDashboardConstants.F=.0002;ShooterDashboardConstants.TARGET_RPM=3375;
   op.init();op.start();op.loop();
   close(encoder.maxAbsPower,0,"manual PID never pulses flywheel without RT");
   op.gamepad1.right_trigger=1;time=.02;op.loop();close(feed.power,0,"manual PID preserves gate pre-open delay");
   time+=GateConstants.PRE_OPEN_SECONDS+.001;op.loop();close(intake.power,IntakeConstants.FIRE_INTAKE_MOTOR_POWER,"manual PID firing intake");close(feed.power,IntakeConstants.FIRE_FEED_MOTOR_POWER,"manual PID firing feed");
   ok(encoder.power<0&&follower.power>0,"manual PID uses KillerKing flywheel directions");
   encoder.maxAbsPower=0;op.gamepad1.b=true;time+=.02;op.loop();close(encoder.maxAbsPower,0,"B stops without a transient flywheel pulse");close(feed.power,0,"B stops feed");
   op.gamepad1.b=false;time+=.02;op.loop();close(follower.power,0,"B remains latched with RT held");
   op.gamepad1.right_trigger=0;time+=.02;op.loop();op.gamepad1.right_trigger=1;time+=.02;op.loop();time+=GateConstants.PRE_OPEN_SECONDS+.01;op.loop();close(feed.power,IntakeConstants.FIRE_FEED_MOTOR_POWER,"RT release permits a fresh shooting request");
   encoder.maxAbsPower=0;op.gamepad1.right_trigger=0;time+=.02;op.loop();close(encoder.maxAbsPower,0,"RT release never pulses the flywheel");close(feed.power,0,"RT release stops feeding");
   op.gamepad1.dpad_up=true;time+=.02;op.loop();close(ShooterDashboardConstants.TARGET_RPM,3400,"up adds 25 RPM");time+=.02;op.loop();close(ShooterDashboardConstants.TARGET_RPM,3400,"holding up does not repeat RPM steps");
   op.gamepad1.dpad_up=false;op.gamepad1.dpad_down=true;time+=.02;op.loop();close(ShooterDashboardConstants.TARGET_RPM,3375,"down subtracts 25 RPM");
   op.gamepad1.right_trigger=1;ShooterDashboardConstants.F=Double.NaN;encoder.maxAbsPower=0;time+=.02;op.loop();close(encoder.maxAbsPower,0,"invalid PIDF never pulses flywheel");close(feed.power,0,"invalid PIDF blocks feeding");
  } finally {
   op.stop();ShooterDashboardConstants.P=saved[0];ShooterDashboardConstants.I=saved[1];ShooterDashboardConstants.D=saved[2];ShooterDashboardConstants.F=saved[3];ShooterDashboardConstants.TARGET_RPM=saved[4];time=0;
  }
  close(encoder.power,0,"manual PID STOP zeroes flywheel");close(intake.power,0,"manual PID STOP zeroes intake");close(feed.power,0,"manual PID STOP zeroes feed");
 }
 public static void main(String[]args)throws Exception{
  if(args.length==1 && args[0].equals("table")){distanceTableCheck();System.out.println("Distance table OK");return;}
  gateTimingCheck();
  manualPidCheck();
  Motor encoder=new Motor(),follower=new Motor();Shooter shooter=new Shooter(new HardwareMap(Map.of("00",encoder.proxy(),"01",follower.proxy())));
  ok(encoder.mode==DcMotor.RunMode.RUN_WITHOUT_ENCODER,"uses software encoder-feedback PIDF");
  ShooterDashboardConstants.TARGET_RPM=2000;ShooterDashboardConstants.P=0;ShooterDashboardConstants.I=0;ShooterDashboardConstants.D=0;ShooterDashboardConstants.F=.0001;
  ShooterDashboardCommand command=new ShooterDashboardCommand(shooter,()->time);command.initialize();time=.02;command.execute();close(shooter.getPower(),.2,"Dashboard F drives actual output");close(follower.power,.2,"actual follower motor power");close(encoder.power,-.2,"actual encoder motor opposite power");
  ShooterDashboardConstants.F=.0002;time=.04;command.execute();close(follower.power,.4,"changing Dashboard F changes motor power next loop");
  ShooterDashboardConstants.P=.0001;time=.06;command.execute();close(follower.power,.5,"changing Dashboard P changes motor power next loop");
  ShooterDashboardConstants.I=.001;time=.08;command.execute();double firstIntegral=follower.power;time=.10;command.execute();ok(follower.power>firstIntegral,"unchanged live I accumulates feedback rather than resetting every loop");
  ShooterDashboardConstants.P=0;ShooterDashboardConstants.I=0;ShooterDashboardConstants.D=.00001;encoder.rpm=1100;time=.12;command.execute();close(follower.power,.38,"Dashboard D differentiates encoder feedback");
  ShooterDashboardConstants.P=Double.NaN;time=.14;command.execute();ok(!command.isConfigurationValid(),"invalid dashboard gain rejected");ok(Double.isFinite(follower.power),"rejected parameters never send NaN to motor");
  // Every other OpMode only calls updateControl() (ShooterCommand, autos): it must follow the same values.
  ShooterDashboardConstants.P=0;ShooterDashboardConstants.D=0;ShooterDashboardConstants.F=.0001;
  Motor matchEncoder=new Motor(),matchFollower=new Motor();Shooter match=new Shooter(new HardwareMap(Map.of("00",matchEncoder.proxy(),"01",matchFollower.proxy())));
  ShooterCommand matchCommand=new ShooterCommand(match,()->time,()->Double.NaN);match.setTargetRpm(2000);matchCommand.initialize();time=.142;matchCommand.execute();close(matchFollower.power,.2,"match command starts from Dashboard gains");
  ShooterDashboardConstants.F=.0003;time=.144;matchCommand.execute();close(matchFollower.power,.6,"match command follows a Dashboard F edit next loop");
  ShooterDashboardConstants.P=.0001;time=.146;matchCommand.execute();close(matchFollower.power,.7,"match command follows a Dashboard P edit next loop");
  ShooterDashboardConstants.P=-1;time=.148;matchCommand.execute();close(matchFollower.power,.7,"negative Dashboard gain keeps the last valid gains");ok(!match.areGainsValid(),"negative Dashboard gain reported");
  ShooterDashboardConstants.P=.0001;time=.15;matchCommand.execute();ok(match.areGainsValid(),"valid again after the gain is corrected");
  int updates=FtcDashboard.configUpdates;match.adjustSelectedGain(1);close(ShooterDashboardConstants.P,.0002,"gamepad step changes the shared Dashboard P");ok(FtcDashboard.configUpdates==updates+1,"gamepad step refreshes the web page");
  time=.152;matchCommand.execute();close(matchFollower.power,.8,"gamepad step changes motor power next loop");
  Motor nextFollower=new Motor();Shooter next=new Shooter(new HardwareMap(Map.of("00",new Motor().proxy(),"01",nextFollower.proxy())));next.setTargetRpm(2000);next.startControl(.152);next.updateControl(.154,Double.NaN);close(nextFollower.power,.8,"the next OpMode keeps the changed gains");
  next.setGains(0,0,0,.0001);ShooterDashboardConstants.F=.0004;next.updateControl(.156,Double.NaN);close(nextFollower.power,.2,"tuner candidate gains ignore Dashboard edits");
  feedShotCountCheck();
  port01EncoderCheck();
  webEditCheck();
  distanceTableCheck();
  targetShapingCheck();
  ShooterLiveTuningConstants.TARGET_RPM=2000;ShooterDashboardConstants.P=.0011;ShooterDashboardConstants.F=.00021;ShooterTuningSession.Settings captured=ShooterTuningSession.Settings.capture();close(captured.p,.0011,"tuner baseline P is the shared P");close(captured.f,.00021,"tuner baseline F is the shared F");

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
  for(int i=0;i<4;i++)r.tick(2000);close(r.intake.getFeedPower(),0,"mechanical gate delay retained");r.until(ShooterLiveTuningCommand.State.FIRING);close(r.intake.getIntakePower(),IntakeConstants.FIRE_INTAKE_MOTOR_POWER,"real firing intake power");close(r.intake.getFeedPower(),IntakeConstants.FIRE_FEED_MOTOR_POWER,"real firing channel power");
  r.gp.left_bumper=true;r.tick(1800);ok(r.command.getState()==ShooterLiveTuningCommand.State.LOADING&&!r.gate.isOpen(),"LB cancels active round and closes gate");close(r.intake.getFeedPower(),-.8,"LB ejects immediately after cancellation");ok(r.command.getSession().current().count()==0,"cancelled round cannot count");r.gp.left_bumper=false;r.tick(2000);
  r.volley(0);ok(r.command.getLastResult()!=null&&!r.command.getLastResult().valid,"empty real firing rejected");ok(r.command.getSession().current().index==0&&r.command.getSession().current().count()==0,"empty round retries current candidate");
  for(int i=0;i<10;i++){int index=r.command.getSession().current().index;r.volley(index==2?100:180);ok(r.command.getLastResult().valid,"loaded real volley accepted "+i);}
  ok(r.command.getSession().balancedVolleys()==2,"ten loaded volleys form balanced two-cycle comparison");ok(r.command.getState()==ShooterLiveTuningCommand.State.LOADING&&!r.gate.isOpen(),"completed volley never automatically fires next group");close(r.intake.getFeedPower(),0,"manual reload gap has no feed");
  r.gp.y=true;r.tick(2000);ok(r.command.getState()==ShooterLiveTuningCommand.State.RESULTS&&r.command.getWinner().index==2,"Y selects winner from measured real volleys");close(r.follower.power,0,"result screen stops flywheel");
  double beforeCoast=r.shooter.getFilteredRpm();r.tick(1500);ok(r.shooter.getFilteredRpm()<beforeCoast,"result graphs continue measuring real coasting speed");close(r.follower.power,0,"measuring coasting never pulses flywheel power");
  r.gp.left_trigger=1;r.tick(1500);close(r.intake.getFeedPower(),.8,"LT still permits loading at result screen");ok(!r.gate.isOpen(),"result-screen loading keeps gate closed");r.gp.left_trigger=0;
  r.gp.a=true;r.tick(2000);ok(r.command.wasCopied(),"A imports selected result only after Y");close(ShooterDashboardConstants.P,.00125,"winning measured P exported to the shared gains");close(ShooterDashboardConstants.F,.0002,"winning F exported to the shared gains");
  r.gp.a=false;r.gp.y=false;r.gp.b=true;r.tick(2000);ok(r.command.getState()==ShooterLiveTuningCommand.State.LOADING&&r.command.getWinner()==null,"B resumes additional real-ball testing without stale winner");r.gp.b=false;
  r.pressA();r.until(ShooterLiveTuningCommand.State.FIRING);r.gp.x=true;r.tick(1800);ok(!r.shooter.isFlywheelEnabled()&&!r.gate.isOpen(),"X pauses and cancels firing");close(r.follower.power,0,"X immediately stops flywheel");close(r.intake.getFeedPower(),0,"X immediately stops feeding");
  r.gp.x=false;r.tick(2000);r.gp.x=true;r.tick(2000);ok(r.shooter.isFlywheelEnabled()&&r.command.getState()==ShooterLiveTuningCommand.State.LOADING,"X resumes without automatically shooting");r.gp.x=false;
  r.pressA();r.until(ShooterLiveTuningCommand.State.FIRING);r.command.end(true);close(r.follower.power,0,"STOP cancels real flywheel");close(r.intake.getFeedPower(),0,"STOP cancels real feeder");ok(!r.gate.isOpen(),"STOP closes gate");
  r=new Rig();r.gp.a=true;r.command.initialize();r.tick(2000);ok(r.command.getState()==ShooterLiveTuningCommand.State.LOADING,"holding A through START does not fire");
  System.out.println("Passed "+checks+" shooter checks: live PIDF motor effects, actual loading/ejection/firing state machine, invalid volleys, repeated balanced trials, selection, cancellation, stopping, result import and one shared set of gains for every OpMode.");
 }
}
