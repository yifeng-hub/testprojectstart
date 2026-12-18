# S2 步态采集

采样固件每 10 ms 把主控已收到的双侧反馈、六轴、步态状态和模式输出写入 RAM。另一个缓冲记录实际被 CAN 发送接口受理的 MIT 帧。采集器只读主控 RAM，可以在不接 PC CAN FD 适配器的情况下采集。使用采集器前，关闭占用同一烧写器的 SWD 监视连接。

## 运行

烧录本分支生成的 `Project/MDK/release/X2MCXA175.bin`。Windows 上使用 Python 3.12 和 pyOCD。采集器默认使用本机 Arm Pack 缓存里的 NXP MCXA175 DFP，也可用 `--pack` 或 `S2_SWD_PACK` 指定。

```powershell
py -3.12 -m pip install pyocd
py -3.12 Tools/swd_training_capture.py --mhz 2 --seconds 60 --label bench_standby
py -3.12 Tools/swd_training_capture.py --mhz 2 --seconds 45 --no-mit --label P01_fit01_normal_walk
```

输出默认位于 `.tmp/captures/`，也可用 `--out` 指定一个新目录。每次采集生成 `observations.csv`、`summary.json` 和可选的 `mit.csv`。采集器提供 `--mhz` 调整时钟。提高时钟后，用各自的实测序号和读速率核对稳定性。停止采集可按 Ctrl+C，已写入的记录会保留。程序报告覆盖量、未读取记录、读重试和时间间隔。观察环 `rows_per_second` 应接近 100，质量核对以 `overwritten`、`unread_at_stop` 和时间间隔为准。

如遇 `Capture failed: already open`，在 Console 中点「断开」，退出 Keil 调试和其他 SWD 采集，等烧写器释放后再运行。采集期间可以保留 Console 页面，在采集结束后再连接 SWD。

## 字段和时间对齐

- `time_ms`、电机 `feedback_ms`、`imu_ms` 和 MIT `time_ms` 使用同一主控时钟。训练时用各源时间戳判断新旧。现有 IMU 任务约 33 Hz，同一份六轴会出现在多条 100 Hz 观测中。使用外部鞋垫时，记录双方都能识别的同步事件或使用共同触发。
- `observations.csv` 的角度使用主控人体坐标，`rotor_mrpm` 保留电机原始速度。`joint_rpm` 按固件在采集头提供的左右方向和减速比换算。本分支沿用左负、右正，旧采集固件未上报方向时也按此换算。减速比默认双侧 9.6，可以用 `--left-ratio` 和 `--right-ratio` 指定实测值。估算负载 `load_cnm` 采用电机原生方向。
- 模式力矩是控制任务生成并被接受的输出，MIT CSV 另存最终提交给 CAN 的载荷。MIT 力矩、位置、速度、Kp、Kd 均按线上格式解码。MIT 的提交成功不表明电机实际出力相同。
- `flags` 的位 0 到 8 依次表示左电机有效、右电机有效、左负载有效、右负载有效、IMU 有效、融合姿态有效、双侧校零有效、模式输出有效、CAN Bus-Off。无效数据在 CSV 中留空。真实的零值保留。
- RAM ABI V1 头位于 `0x20016300`。头偏移 `40` 和 `44` 字节分别是左、右方向（小端 `int32`，取值 ±1）。旧固件在两个位置均为 0。64 字节头后依次是 128 条 160 字节观测、256 条 40 字节 MIT 记录。每条首尾均含提交序号。采集器只读观测约 16 kB/s，双侧同时按 5 ms 提交 MIT 时再增加约 16 kB/s。

## 试采时长

先用台架跑 60 秒，核对采样速率和序号。正式试采每段平地连续步行录 30–60 秒，慢走、自然走、快走各录 2–3 段。站立、移重心、起步、停步和重穿戴分别录成独立片段，便于标注。首轮每人以约 4–8 分钟有效数据为目标，保留零助力基线，按人和穿戴轮次分开训练集与验证集。
