#!/usr/bin/env python3
"""Check routes for both alliances and three-tip shot readiness without hardware."""
import os, subprocess, tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
CACHE=Path.home()/'.gradle/caches/modules-2/files-2.1'
JAVA=Path(os.environ.get('JAVA_HOME','/Library/Java/JavaVirtualMachines/jdk-17.jdk/Contents/Home'))/'bin'
with tempfile.TemporaryDirectory(prefix='killerking-three-tips-') as directory:
    temp=Path(directory)
    mock=temp/'Constants.java'
    mock.write_text('package org.firstinspires.ftc.teamcode.pedro; public final class Constants { public static final com.pedropathing.algorithm.ForesightConfig foresightConfig = new com.pedropathing.algorithm.ForesightConfig(c -> {}); }')
    cp=os.pathsep.join(map(str,[temp,ROOT/'TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes',next((CACHE/'com.pedropathing/core/3.0.2').rglob('core-3.0.2.jar'))]))
    checks = ['RouteMirrorCheck', 'ThreeTipsShotGuardCheck']
    sources = [str(Path(__file__).with_name(name + '.java')) for name in ['ReferenceRedRoute', *checks]]
    subprocess.run([str(JAVA/'javac'),'-cp',cp,'-d',str(temp),str(mock),*sources],check=True)
    for check in checks:
        subprocess.run([str(JAVA/'java'),'-cp',cp,'org.firstinspires.ftc.teamcode.opmodes.autos.' + check],check=True)
