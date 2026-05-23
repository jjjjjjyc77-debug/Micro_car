# FinalWork7.0 + DNB7.0 当前基线记录

本文件记录阶段 0 的 PC 闭环基线：STM32 负责雷达采集、里程计和电机 PID；PC 端 `DNB7.0/main_dwa.py` 负责 SLAM、DWA 和速度下发。后续把 SLAM/A*/DWA 移植到 STM32 前，应以此作为行为对照。

## 当前链路

```mermaid
flowchart LR
  Lidar[RPLidar] --> MCU[FinalWork7.0 STM32]
  Encoder[编码器 + MPU6500] --> MCU
  MCU -->|0x01 LidarScan, 500点| PC[DNB7.0 bt.py]
  MCU -->|0x02 Pose, 20Hz目标| PC
  PC -->|BreezySLAM + DWA| Cmd[#v1=left v2=right$]
  Cmd --> MCU
  MCU --> PID[100Hz PID + PWM]
```

## 固件基线

- 主工程：`FinalWork7.0`。
- 蓝牙串口：`USART3`，启动时由 `9600` 切到 `921600`。
- 上行协议：`AA 55 | TYPE | LEN(LE) | PAYLOAD | CRC16(LE)`，CRC 为 CCITT-FALSE。
- 上行雷达：`TYPE=0x01`，payload 为 `scan_seq`、`n_points=500` 和 500 个 `{angle_cdeg, dist_mm}`，角度步进 `0.72 deg`。
- 上行位姿：`TYPE=0x02`，payload 为 `x_mm, y_mm, theta_mrad`，由里程计快照生成，发送周期目标为 `50 ms`。
- 下行控制：ASCII `#v1=<left_mps>v2=<right_mps>$`，左右轮目标速度单位 `m/s`，合法命令持续生效直到下一条合法命令覆盖。
- 控制中断：`TIM6` 以 `10 ms` 周期执行 `Odom_Update(0.01f)` 和 `Motion_Update()`；重计算不在中断内运行。
- 电机闭环：`Motion_Update()` 读取蓝牙左右轮目标速度，调用 `SpeedPID_Update()`，再做静摩擦补偿、缩放和 `Motor_SetSigned()`。

关键代码位置：

- `FinalWork7.0/Core/Inc/bt_proto.h`
- `FinalWork7.0/Core/Src/bt_proto.c`
- `FinalWork7.0/Core/Src/bluetooth.c`
- `FinalWork7.0/Core/Src/main.c`
- `FinalWork7.0/Core/Src/odom.c`

## PC 端基线

- 主入口：`DNB7.0/main_dwa.py`。
- 蓝牙桥：`DNB7.0/bt.py`，默认 `COM5 @ 921600`。
- 雷达 API：`radar_get_circle_data()` 阻塞等待一帧上行雷达，将 MCU 500 bin 转为 360 度数组，并保留旧版 `reverse + 180 deg` 坐标校正。
- 位姿 API：`get_pose()` 返回 `(x_m, y_m, theta_rad, ts_ms)`，作为 BreezySLAM 的 `pose_change` 来源。
- 控制 API：`set_car_state(v, w)` 将 PC 端 DWA 输出的 `v/w` 转为左右轮速度并下发 ASCII 命令。
- SLAM：`RMHC_SLAM(SimuLidar(), 1000, MAP_SIZE_METERS, hole_width_mm=200, map_quality=10, max_search_iter=700, random_seed=42)`。
- 地图：PC 端 `1000 x 1000` bytearray，初值 `230`。
- 控制线程：`thread_car_move_func()` 从地图提取障碍，调用 `dwa_Core()`，再执行 `bt.set_car_state(v * 1.1, w)`。

## 基线采集脚本

新增 `DNB7.0/baseline_record.py` 用于复测通信、雷达、位姿和下行控制链路。默认只接收数据，不会让车动：

```powershell
cd "d:\北京邮电大学陈瑞廷\大学\大三\大三下\微处理器系统设计\Project\DNB7.0"
python baseline_record.py --duration 30 --out baseline_record.json
```

需要验证 PC 下发速度链路时，先架空小车或放到开阔区域，再运行：

```powershell
python baseline_record.py --duration 30 --control-test --control-speed 0.05 --control-hold 0.5 --out baseline_record_control.json
```

输出 JSON 记录以下字段：

- `serial`：端口、波特率、协议说明。
- `lidar`：雷达帧数、估计频率、平均有效点数、帧间隔。
- `pose`：轮询观察到的位姿更新数、估计频率、末次位姿。
- `pc_control`：是否执行下行控制测试、实际下发的左右轮速度。

## 当前环境观察

- Cursor 终端记录显示曾运行 `DNB5.0/main_dwa.py`，失败原因是当前 Python 环境缺少 `PyQt5`；这不是 `DNB7.0` 的实测结果，但提示运行 `main_dwa.py` 或 `vis.py` 前需确认依赖。
- 本次记录未连接实物串口采集，因此没有写入实际帧率数值。实机复测后应保留 `baseline_record.json`、运行视频和串口日志，作为后续 MCU 端 SLAM/DWA 移植的对照。

## 实测记录表

| 项目 | 期望/来源 | 实测值 | 备注 |
| --- | --- | --- | --- |
| 串口 | `COM5 @ 921600` | 待测 | 与 `DNB7.0/bt.py` 配置一致 |
| 雷达上行 | `0x01 LidarScan`，500 点/帧 | 待测 | 用 `baseline_record.py` 统计 `lidar.hz` |
| 位姿上行 | `0x02 Pose`，目标 20 Hz | 待测 | 用 `baseline_record.py` 统计 `pose.hz_seen_by_polling` |
| PC SLAM | `RMHC_SLAM`，1000x1000 地图 | 待测 | 运行 `DNB7.0/main_dwa.py` 观察可视化 |
| PC 控制下发 | `#v1=<left_mps>v2=<right_mps>$` | 待测 | 用 `--control-test` 或 `main_dwa.py` 验证 |
| MCU PID 执行 | `TIM6 100Hz` | 待测 | OLED/SWV/实际轮速对照 |
| 依赖状态 | 需要 `pyserial`, `numpy`, `PyQt5/pyqtgraph` 等 | 待测 | 当前终端曾提示缺少 `PyQt5` |

## 后续对照要求

迁移 SLAM/A*/DWA 到 STM32 后，至少对比以下指标：

- 同一场地、同一起点下，雷达有效点数和位姿连续性是否退化。
- 蓝牙上行带宽是否从完整雷达帧转为地图/路径/状态后更稳定。
- PC 下发速度断开后，STM32 是否仍能稳定完成局部避障与 PID 控制。
- RAM/Flash、主循环耗时和 TIM6 控制周期是否满足课程约束。
