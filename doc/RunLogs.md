# 红蓝手动程序的运行日志

适用于 Red、Blue、Red Tuning 和 Blue Tuning。首次使用需要安装完整 APK，新增的 Android 进程需要通过安装注册。只热更新 Java 类无法注册。自动程序和独立测试入口保持原样。

## 拉取

Windows 上连好车的 Wi-Fi 后，双击项目根目录的 `watch-logs.cmd`。看到 `Waiting for completed CSV files` 就保持窗口开启。每次 STOP 后看到 `Saved` 即可去同目录下的 `RunLogs` 查看文件。如果打开记事本，关掉并确认双击的是 `.cmd` 文件。

也可以在项目根目录打开 PowerShell，运行下面的命令。已经通过 USB 或 ADB 连上单台设备时省略 `-Connect 192.168.43.1:5555`。RemoteSigned 仅对本次 PowerShell 进程生效。

```powershell
powershell.exe -NoProfile -ExecutionPolicy RemoteSigned -File .\pull-logs.ps1 -Connect 192.168.43.1:5555 -Watch
```

- 每次 START 自动记录。Driver Station 的「CSV 日志」显示已写行数、累计丢帧数或错误。
- STOP 先停机构，后台写完后把扩展名从 `.part` 改为 `.csv`。脚本每 2 秒检查一次，拉到项目的 `RunLogs\`，跳过已下载的文件。按 Ctrl+C 结束监听。
- 只拉一次可去掉 `-Watch`。多台设备用 `-Serial 设备序列号` 替换 `-Connect 192.168.43.1:5555`。
- 断电或异常退出后，重新连接并把 `-Watch` 换成 `-IncludePartial` 可取回已经写入的片段。最后一批可能缺失。脚本不删除车上的原件。
- 车上目录为 `/sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RunLogs/`。文件名包含车上时间戳、阵营、模式及随机后缀。卸载 App 前先拉取。

## 分析一轮四球

找 `g1_rt` 按下后 `gate_open` 变为 1 的那一行，再找 `feeding` 变为 1 的时刻。前者是开挡指令，后者是本轮首次正向送料指令。两者都不能证明机械已到位或球已出手。

| 观察对象 | CSV 列与含义 |
| --- | --- |
| 时间 | `time_ms` 从本局开始计时，`unix_ms` 是 Hub 时钟，`dt_ms` 为相邻采样间隔，`dropped` 是累计丢帧数 |
| 电源 | `battery_v` 取有效 Hub 读数的最小值。电压、两路电流约每 100 ms 更新，`electrical_age_ms` 是读数年龄，超过 300 ms 留空 |
| 飞轮 | `shooter_raw_rpm` 原始编码器，`shooter_rpm` 滤波反馈，`shooter_requested_rpm` 平滑前请求，`shooter_target_rpm` 控制目标，`shooter_power` 输出，`assist_cmd` 额外功率指令，达到功率上限时实际增加量会变小 |
| 控制 | `shooter_mode` 指明当前控制器。原 PIDF 读取 `pidf_*`，四球 PIDF 读取 `four_ball_*`。掉速检测 `dip_*` 只能辅助分析，不能当作实际出球数 |
| 四球 PIDF | `four_ball_p_power`、`integral_power`、`four_ball_d_power`、`four_ball_f_power` 分别为 P、I、D、F 的功率贡献。`assist_added` 是限幅后实际增加的功率指令。旧版 CSV 缺少部分列 |
| 四球计时 | `assist_elapsed_ms` 从控制器首次接受本轮送料开始计时，松开或起始转速不合格时留空。与采样时的 `feed_elapsed_ms` 可能相差一部分循环时间。按前者核对补偿窗口和当前生效的 `four_ball_p` |
| 挡球和送料 | `gate_delay_set_ms` 预开设定，`gate_delay_last_ms` 本轮开挡到送料的指令间隔，`feed_elapsed_ms` 从开始送料计时 |
| Intake 和 Transit | `intake_power`、`transit_power` 为指令，`intake_a`、`transit_a` 为电流。03 和 02 未接编码器，测速列留空。日后接线并选对电机型号，在 IntakeConstants 打开对应 ENCODER_CONNECTED 开关，读数按 SDK 配置的每转计数换算 |
| 定位和自瞄 | `od_x_in`、`od_y_in`、`od_heading_deg` 为当前 Pinpoint 位姿。视觉位姿对应曝光时刻。`od_rewrites` 记录视觉写回次数，`calibration` 记录判断结果。云台模拟量缺失时 `turret_feedback_deg` 是估计值 |
| 其他 | `drive_*` 底盘功率，`imu_yaw_deg` 驾驶 IMU，`scoop_*` 花铲，`lights_cmd` 灯光，`g1_*` 和 `g2_*` 是主副操手柄 |

每次调度结束复制一帧，末行标记 STOP。STOP 行的转速与定位是最后一次可用读数，电机停转需要时间。Hub 读数在 RC 进程的后台线程采集，编码、进程通信和写盘均不占用控制循环。写盘在私有 `:runlog` 进程完成。队列最多缓存 256 帧，写盘跟不上时计数丢帧，STOP 独立保留。
