package org.firstinspires.ftc.teamcode.logging;

import org.firstinspires.ftc.robotcore.internal.system.RobotApplication;

/** 主进程照常启动 FTC。独立写盘进程不重复启动 SDK 的 logcat 和 Control Hub 看门狗。 */
public final class KillerKingApplication extends RobotApplication {
    // Android 在 Application.onCreate 之前初始化本进程的 ContentProvider。
    static boolean logProcess;

    @Override public void onCreate() {
        if (!logProcess) super.onCreate();
    }
}
