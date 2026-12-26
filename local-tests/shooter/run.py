#!/usr/bin/env python3
"""Host checks for real software PIDF and autotuner selection; never connects to a robot."""
import os, subprocess, sys, tempfile, zipfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
CACHE = Path.home()/'.gradle/caches/modules-2/files-2.1'
JAVA = Path(os.environ.get('JAVA_HOME', '/Library/Java/JavaVirtualMachines/jdk-17.jdk/Contents/Home'))/'bin'
MOCKS = {
# Avoid Android's OpenGL orientation math: this runner supplies a fake IMU with zero yaw.
'RevHubOrientationOnRobot.java': """package com.qualcomm.hardware.rev;
import com.qualcomm.robotcore.hardware.ImuOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
public class RevHubOrientationOnRobot implements ImuOrientationOnRobot {
 public enum LogoFacingDirection {UP,DOWN,LEFT,RIGHT,FORWARD,BACKWARD}
 public enum UsbFacingDirection {UP,DOWN,LEFT,RIGHT,FORWARD,BACKWARD}
 public RevHubOrientationOnRobot(LogoFacingDirection logo,UsbFacingDirection usb){}
 public Quaternion imuCoordinateSystemOrientationFromPerspectiveOfRobot(){return null;}
 public Quaternion imuRotationOffset(){return null;}
 public Quaternion angularVelocityTransform(){return null;}
}""",
'HardwareMap.java': '''package com.qualcomm.robotcore.hardware;
import java.util.*;
public class HardwareMap {
 private final Map<String,Object> devices;
 public HardwareMap(Map<String,Object> devices){this.devices=devices;}
 public <T>T get(Class<? extends T> type,String name){return type.cast(devices.get(name));}
 public <T>T tryGet(Class<? extends T> type,String name){return type.cast(devices.get(name));}
 public <T>List<T> getAll(Class<? extends T> type){List<T> result=new ArrayList<>();for(Object d:devices.values())if(type.isInstance(d))result.add(type.cast(d));return result;}
}''',
'RobotLog.java': '''package com.qualcomm.robotcore.util;
public class RobotLog {public static void ii(String t,String f,Object...a){}public static void ww(String t,String f,Object...a){}public static void ee(String t,String f,Object...a){}public static void ee(String t,Throwable e,String f,Object...a){}}
''',
'FtcDashboard.java': '''package com.acmerobotics.dashboard;
import java.util.*;import com.acmerobotics.dashboard.telemetry.TelemetryPacket;import org.firstinspires.ftc.robotcore.external.Telemetry;
public class FtcDashboard {
 private static final FtcDashboard INSTANCE=new FtcDashboard();public static final List<TelemetryPacket> packets=new ArrayList<>();
 public static FtcDashboard getInstance(){return INSTANCE;}public Telemetry getTelemetry(){return null;}
 public void sendTelemetryPacket(TelemetryPacket p){packets.add(p);}
 public static int configUpdates;public void updateConfig(){configUpdates++;}
}'''
}
with tempfile.TemporaryDirectory(prefix='killerking-shooter-check-') as directory:
    temp = Path(directory)
    cp = [str(temp), str(ROOT/'TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes')]
    for group,artifact,version in [('org.ftclib.ftclib','core','2.1.1'),('org.firstinspires.ftc','RobotCore','12.0.0'),('org.firstinspires.ftc','Hardware','12.0.0'),('com.acmerobotics.slothboard','dashboard','0.3.2+0.6.0')]:
        aar = next((CACHE/group/artifact/version).rglob('*.aar'))
        jar = temp/(group+'-'+artifact+'.jar')
        with zipfile.ZipFile(aar) as z: jar.write_bytes(z.read('classes.jar'))
        cp.append(str(jar))
    cp += [str(next((CACHE/'com.acmerobotics.slothboard/core/0.3.2+0.6.0').rglob('core-0.3.2+0.6.0.jar'))),str(Path(os.environ.get('ANDROID_HOME',str(Path.home()/'Library/Android/sdk')))/'platforms/android-34/android.jar')]
    cp.append(str(max((CACHE/'com.google.code.gson/gson').rglob('gson-*[0-9].jar'))))
    files=[]
    for name,code in MOCKS.items():
        path=temp/name;path.write_text(code);files.append(str(path))
    sysid = sys.argv[1:] == ['--sysid']
    test = 'sysid.SysIdCheck' if sysid else 'ShooterTuningCheck'
    files.append(str(Path(__file__).with_name('SysIdCheck.java' if sysid else 'ShooterTuningCheck.java')))
    if sys.argv[1:] == ['--compare']:
        test = 'ShooterComparisonCheck'
        files.append(str(Path(__file__).with_name(test + '.java')))
    runlog = sys.argv[1:] == ['--runlog']
    if runlog:
        cp.append(str(next((CACHE/'com.pedropathing/core/3.0.2').rglob('core-3.0.2.jar'))))
        files.append(str(Path(__file__).with_name('RunLogCheck.java')))
    cp=os.pathsep.join(cp)
    subprocess.run([str(JAVA/'javac'),'-sourcepath',str(temp/'empty'),'-cp',cp,'-d',str(temp),*files],check=True)
    traces = [str(ROOT/'doc/shooter-3375'/f'{name}.csv') for name in
              ('run3','run4','transit1','transit2','transit3')] if test == 'ShooterComparisonCheck' else []
    if runlog:
        subprocess.run([str(JAVA/'java'),'-cp',cp,'org.firstinspires.ftc.teamcode.logging.RunLogCheck',str(temp)],check=True)
    else:
        subprocess.run([str(JAVA/'java'),'-cp',cp,'org.firstinspires.ftc.teamcode.tests.' + test,*traces],check=True)
