#!/usr/bin/env python3
"""Run after :TeamCode:assembleDebug; uses the compiled handoff with cached FTC/Pedro APIs."""
import os
from pathlib import Path
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[2]
CLASSES = ROOT / 'TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes'
CACHE = Path(os.environ.get('GRADLE_USER_HOME', Path.home() / '.gradle')) / 'caches/modules-2/files-2.1'
JAVA = Path(os.environ['JAVA_HOME']) / 'bin' if 'JAVA_HOME' in os.environ else None

def java_tool(name):
    return str(JAVA / name) if JAVA else name

with tempfile.TemporaryDirectory(prefix='killerking-handoff-test-') as directory:
    temp = Path(directory)
    pedro = next((CACHE / 'com.pedropathing/core/3.0.2').rglob('core-3.0.2.jar'))
    paths = [temp, CLASSES, pedro]
    for artifact in ('RobotCore', 'Hardware'):
        package = next((CACHE / 'org.firstinspires.ftc' / artifact / '12.0.0').rglob('*.aar'))
        jar = temp / (artifact + '.jar')
        with zipfile.ZipFile(package) as archive:
            jar.write_bytes(archive.read('classes.jar'))
        paths.append(jar)
    cp = os.pathsep.join(map(str, paths))
    subprocess.run([java_tool('javac'), '-cp', cp, '-d', str(temp),
                    str(Path(__file__).with_name('AutoEndPoseCheck.java'))], check=True)
    subprocess.run([java_tool('java'), '-cp', cp, 'AutoEndPoseCheck'], check=True)
