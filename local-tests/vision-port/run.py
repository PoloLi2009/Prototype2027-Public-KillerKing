#!/usr/bin/env python3
"""Run after :TeamCode:assembleDebug. Uses cached SDKs and fake devices; never contacts a robot."""
import os, subprocess, sys, tempfile, zipfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
CLASSES = ROOT / 'TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes'
CACHE = Path.home() / '.gradle/caches/modules-2/files-2.1'
JAVA = Path(os.environ.get('JAVA_HOME', '/Library/Java/JavaVirtualMachines/jdk-17.jdk/Contents/Home')) / 'bin'
MOCKS = {'HardwareMap.java': 'package com.qualcomm.robotcore.hardware;\nimport java.util.Map;\npublic class HardwareMap {\n private final Map<String,Object> devices;\n public HardwareMap(Map<String,Object> devices){this.devices=devices;}\n public <T>T get(Class<? extends T> type,String name){return type.cast(devices.get(name));}\n public <T>T tryGet(Class<? extends T> type,String name){return type.cast(devices.get(name));}\n}\n', 'GoBildaPinpointDriver.java': 'package com.qualcomm.hardware.gobilda;\nimport org.firstinspires.ftc.robotcore.external.navigation.*;\npublic class GoBildaPinpointDriver {\n public enum EncoderDirection{FORWARD,REVERSED}\n public enum DeviceStatus{READY,NOT_READY}\n public Pose2D pose;\n public void setOffsets(double x,double y,DistanceUnit u){}\n public void setEncoderDirections(EncoderDirection x,EncoderDirection y){}\n public void resetPosAndIMU(){}\n public void update(){}\n public DeviceStatus getDeviceStatus(){return DeviceStatus.READY;}\n public Pose2D getPosition(){return pose;}\n public void setPosition(Pose2D p){pose=p;}\n public double getVelX(DistanceUnit u){return 0;}\n public double getVelY(DistanceUnit u){return 0;}\n public double getHeadingVelocity(UnnormalizedAngleUnit u){return 0;}\n}\n', 'RobotLog.java': 'package com.qualcomm.robotcore.util;\npublic class RobotLog {public static void ii(String tag,String fmt,Object...a){} public static void ee(String tag,Throwable t,String fmt,Object...a){}}\n', 'Limelight3A.java': 'package com.qualcomm.hardware.limelightvision;\npublic class Limelight3A {\n public LLResult latest;public boolean connected=true;\n public void setPollRateHz(int rate){}public void start(){}public void stop(){}\n public boolean isConnected(){return connected;}public LLResult getLatestResult(){return latest;}\n public boolean pipelineSwitch(int pipeline){return true;}\n}\n', 'LLResult.java': 'package com.qualcomm.hardware.limelightvision;\nimport java.util.*;\nimport org.firstinspires.ftc.robotcore.external.navigation.Pose3D;\npublic class LLResult {\n public Pose3D pose; public double timestamp=1; public int pipeline,tags=2,fiducialCount=2,id=38;\n public boolean valid=true;public long age,control=System.currentTimeMillis()+10000;\n public double latency=30,area=.01;\n public int getPipelineIndex(){return pipeline;} public boolean isValid(){return valid;}\n public double getTimestamp(){return timestamp;} public long getStaleness(){return age;}\n public long getControlHubTimeStamp(){return control;}\n public double getCaptureLatency(){return latency;} public double getTargetingLatency(){return 0;}\n public Pose3D getBotpose(){return pose;} public int getBotposeTagCount(){return tags;}\n public List<LLResultTypes.FiducialResult> getFiducialResults(){List<LLResultTypes.FiducialResult> list=new ArrayList<>();for(int i=0;i<fiducialCount;i++)list.add(new LLResultTypes.FiducialResult(id+i,area));return list;}\n}', 'LLResultTypes.java': 'package com.qualcomm.hardware.limelightvision;\npublic class LLResultTypes {public static class FiducialResult {\n private int id; private double area;\n public FiducialResult(int id,double area){this.id=id;this.area=area;}\n public int getFiducialId(){return id;} public double getTargetArea(){return area;}\n}}'}
with tempfile.TemporaryDirectory(prefix='killerking-vision-test-') as directory:
    temp = Path(directory)
    cp = [str(temp), str(CLASSES)]
    cp.append(str(next((CACHE/'com.pedropathing/core/3.0.2').rglob('core-3.0.2.jar'))))
    for group, artifact, version in [('org.ftclib.ftclib','core','2.1.1'), ('org.firstinspires.ftc','RobotCore','12.0.0'), ('org.firstinspires.ftc','Hardware','12.0.0'), ('com.acmerobotics.slothboard','dashboard','0.3.2+0.6.0')]:
        package = next((CACHE/group/artifact/version).rglob('*.aar'))
        jar = temp / (group + '-' + artifact + '.jar')
        with zipfile.ZipFile(package) as archive: jar.write_bytes(archive.read('classes.jar'))
        cp.append(str(jar))
    cp.append(str(next((CACHE/'com.acmerobotics.slothboard/core/0.3.2+0.6.0').rglob('core-0.3.2+0.6.0.jar'))))
    sdk = Path(os.environ.get('ANDROID_HOME', str(Path.home()/'Library/Android/sdk')))
    cp.append(str(sdk/'platforms/android-34/android.jar'))
    files = []
    for name, code in MOCKS.items():
        file = temp/name; file.write_text(code); files.append(str(file))
    files.append(str(Path(__file__).with_name('VisionPortCheck.java')))
    files.append(str(Path(__file__).with_name('AutoVisionCheck.java')))
    classpath = os.pathsep.join(cp)
    subprocess.run([str(JAVA/'javac'), '-sourcepath', str(temp/'empty'), '-cp', classpath, '-d', str(temp), *files], check=True)
    subprocess.run([str(JAVA/'java'), '-cp', classpath, 'org.firstinspires.ftc.teamcode.subsystems.vision.AutoVisionCheck'], check=True)
    if sys.argv[1:] != ['--auto']:
        subprocess.run([str(JAVA/'java'), '-cp', classpath, 'org.firstinspires.ftc.teamcode.subsystems.vision.VisionPortCheck'], check=True)
