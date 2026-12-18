# MCXA175 主控工程代码说明

本工程是主控设备，使用 FreeRTOS 管理 CAN FD 通信。主控构造控制、参数和升级命令，解析从设备反馈；主控自身通过独立裸机 Bootloader 升级。启动后只接收反馈，不自动使能或驱动电机，业务任务需主动提交周期命令。协议依据根目录 PDF，缺失定义及勘误见文档末尾 V1.0.1 补充章节和 [协议补充说明](Docs/CANFD协议补充说明.md)。

## 工程目录及模块职责

| 目录 / 文件 | 职责 |
|---|---|
| `Application/Src/main.c` | 设置 App 向量表，初始化板级硬件及串口，创建 CAN 任务，启动调度器 |
| `Application/Inc/canfd_app.h`、`Src/canfd_app.c` | 跨任务请求队列、收发队列轮询、5ms 调度、Bus-Off 恢复及状态快照 |
| `Application/Inc/canfd_protocol.h`、`Src/canfd_protocol.c` | 与硬件无关的主控协议：命令构造、反馈解析、ACK 重试、周期发送、远端 OTA 发送 |
| `Application/Inc/canfd_local_update.h`、`Src/canfd_local_update.c` | 主控自身 OTA 接收服务，仅处理维护 ID 0x501；校验、写 Update、提交升级、响应后复位 |
| `Bootloader/Common/ota_storage.*` | 分区定义、CRC32、向量检查、双扇区升级记录及 Update 到 App 的拷贝 |
| `Bootloader/Common/boot_flow.c` | 首次建立工厂镜像记录，恢复中断的拷贝，校验安装镜像 |
| `Bootloader/Src/main.c` | 裸机启动、关闭中断与 SysTick、设置 VTOR/MSP、跳转 App；异常镜像停留待 SWD 修复 |
| `Bootloader/MDK/MCXA175_Bootloader.uvprojx` | 独立 Keil Bootloader 工程，无 FreeRTOS 源码 |
| `BSP/Board` | 板级时钟、引脚、LED、FlexIO UART 初始化 |
| `BSP/Drivers/CANFD` | CAN FD Mailbox 中断和软队列；仲裁 1Mbit/s、数据 5Mbit/s、标准帧、FD+BRS |
| `BSP/Drivers/FLASH` | ROM Flash 驱动、范围检查、擦除/写入粒度保护 |
| `BSP/Drivers/I2C、SPI、WDOG` | 保留的通用外设 BSP |
| `BSP/Drivers/ADC` | 历史 ADC 源码，当前主控工程不编译，不初始化 |
| `Config` | SDK 配置；App 偏移 0x10000，Bootloader 偏移 0 |
| `Project/MDK` | App Debug / Release 工程和 192KiB 链接脚本 |
| `Tests/Protocol` | 主机协议、OTA、模拟 Flash 断电恢复测试及运行脚本 |
| `Tests/CANFD、FLASH、SPI` | 原有可选硬件测试；生产主程序不调用这些测试 |
| `Tools/canfd_ota.py` | python-can OTA 发送工具，支持主控自身和远端协议；可仅生成帧不接硬件 |
| `Tools/merge_factory.py` | 合并 Bootloader 和 App 的首次烧录 BIN，检查分区长度和向量 |
| `ThirdParty/NXP_SDK`、`rtos` | SDK/CMSIS 与 FreeRTOS 第三方源码 |

自编 PWM 驱动、板级 PWM 引脚初始化、主程序 PWM 启动和工程 PWM 引用已删除。第三方 SDK 中保留厂商原始文件，不实现主控本地电机控制环、PWM 输出或电机状态机。

## CAN 任务与业务调用

CAN 任务每个 RTOS tick 调度一次，当前 tick=200Hz，即 5ms。中断仅收发入队和更新诊断状态，解析、Flash 和重试均在任务中执行。标准帧 ID 硬件掩码为 0，不按单个 ID 过滤；任务按协议 ID 和格式检查后解析。RX/TX 软件队列各 32 帧，请求队列 8 项。扩展帧和经典 CAN 帧不是本协议帧。

其他任务调用 `CANFD_App*` 队列 API；返回 true 仅代表成功入队。实际接受/拒绝及反馈通过 `CANFD_AppGetNode()`、`CANFD_AppOTAGetStatus()` 和 `g_canfd_app_status` 查看。`CANFD_Master*` 状态机 API 仅供 CAN 任务独占调用；纯帧构造函数无共享状态，可在业务任务调用。

```c
/* 由业务任务按工作状态调用；没有默认周期运动命令。 */
bsp_canfd_frame_t frame;
if (CANFD_MasterBuildVelocity(1U, 1500000, 500U, 300U, 20U, &frame))
{
    if (!CANFD_AppSubmit(&frame, true, 5U))
    {
        /* 请求队列已满或尚未初始化，由业务决定重试/停止。 */
    }
}
```

速度单位为 0.001rpm，位置 0.001°，力矩 0.001N·m；MIT 模式使用 IEEE754 float32，单位沿用原 PDF。周期必须是 5ms 的正整数倍且小于控制超时；MIT 使用原协议隐含 20ms 超时。周期发送不积压补发错过的周期；发送失败时等待下一周期。`CANFD_AppStopCycle(1U)` 只停止主控发送，主动停机请提交动作停止或急停命令。

每个节点拥有独立 16bit Seq。普通 ACK 事务首发加最多 3 次重试，间隔 50ms，重发使用同一 Seq 和原始载荷。每节点仅一个待确认事务；参数操作与周期控制不并行。参数读取须收到 0x3C0+Node 的完整响应，普通 ACK 不提前完成读取。急停取消对应节点的待确认命令和周期发送，BSP 中止旧发送并清除待发队列后立即提交急停；其他节点被清除的周期帧在下一周期更新，普通事务仍按超时重试。反馈保存符号值、状态、故障、版本、时间戳及序号丢帧计数。严重故障/FAULT 状态停止该节点后续周期发送。反馈离线判断由业务读取时间戳完成。

远端 OTA 通过 `CANFD_AppOTAStart(node, &image)` 发起；必须先停止该节点周期控制并结束普通待确认事务。镜像读回调和 user 在会话结束前必须一直有效。先分次检查源 CRC，再按 START→ERASE→DATA→VERIFY→ACTIVATE 推进。数据块 48 字节，末包实际长度，CRC16 覆盖填零后的固定区域。逐帧匹配节点、命令、Seq、Session、块号。擦除、镜像校验和激活的重试间隔为 1.5 秒，其余命令为 500 ms，最多重试 5 次。激活后用停机指令唤起反馈，等待最多 30 秒确认目标版本。升级结束后电机保持停机。目标设备须实现补充协议，本工程不包含目标电机端升级程序。

### 通过涂鸦模组升级 S2 电机

用链接到 `0x8000` 的 S2 电机 OTA App BIN 制作电机包。填写目标电机在 CAN `0x31` 中应上报的三段版本。左、右电机对应涂鸦从 MCU 通道 `10`、`11`，在涂鸦平台给对应通道配置升级版本和包文件。两侧固件不同的时候分别打包。

```powershell
py -3.12 Tools/pack_tuya_motor_ota.py S2_MCXA175_application_OTA.bin --version 1.0.2 --side left --output motor_left_ota.bin
```

主控用现有涂鸦 UART 接收 `0x0A`/`0x0B`，约定最大分包 256 字节。8 字节启动帧显式指定从 MCU 通道，包内目标须与通道一致。4 字节启动帧按包内目标执行，调试时可以选 `--side both` 验证双机并行升级。主控 Update 分区的容量为 192 KiB，扣除 32 字节包头后，电机 BIN 最大为 196576 字节。

升级须在本地待机发起，电量至少 20%。接收期间互锁主控自身 OTA、助力、校零和大脑接管。电机停机反馈有效后才发送 CAN FD OTA。左右侧各有独立会话，分别确认每个数据包和新版本。先依次启动并擦除两侧的暂存区，随后并行传输数据。每个数据包的 ACK 到达后立即调度该侧的下一包，两个会话共用 CAN 发送队列。同版本跳过写入，较低版本拒绝。`0x0B` 最后一帧的应答确认主控已收齐并校验镜像。电机升级结果通过后续 `0x01` 产品信息报文的 `ma` 字段反馈，主控版本字段照常保留。必要时可从 SWD 查看 `tuya_motor_ota.c` 内的 `s_ota`，其中 `completed` 和 `failed` 的 bit0、bit1 分别对应左、右电机。

涂鸦通道配置和升级时序见 [MCU OTA 协议](https://developer.tuya.com/en/docs/mcu-standard-protocol/MCUSDK-wifi-mcuota?id=Kd2fv0vlx6wp4)及[产品信息字段](https://developer.tuya.com/en/docs/mcu-standard-protocol/MCUSDK-wifi-base?id=Kd2bxu84567gk)。

从同级 S2_console 的 SWD 固件升级页可以把 S2MO 写入同一个 Update 区。主控通过固定 RAM 邮箱 `0x2001DB80` 接收暂存区占用与转发请求。收到转发请求后，主控在本地待机和电量检查通过时，重新校验暂存包的目标、版本、长度和 CRC32，再进入与涂鸦相同的电机 OTA 流程。

### 面板重置涂鸦配对

同时按住 M 和「−」约 5 秒，档位灯快闪提示。灯提示后、满 10 秒前松开任意一键，主控向涂鸦模组发送配对重置命令。继续按满 10 秒会停止电机输出并回到本地待机，将面板预设恢复为强力 5 档、快捷模式恢复为强力和 AI，再重置配对。面板恢复反馈持续约 2 秒。

配对重置由涂鸦串口任务在模组初始化完成且电机 OTA 空闲时执行。主控的 s_tuya_diag 记录配对重置发送、模组确认和拒绝次数。恢复面板预设保留关节零点和电机工艺参数。

## 主控自身 OTA 与 Flash 分区

| 分区 | 起始地址 | 长度 | 用途 |
|---|---:|---:|---|
| Bootloader | 0x00000000 | 64KiB | 独立裸机启动与拷贝 |
| App | 0x00010000 | 192KiB | 主控 FreeRTOS 程序 |
| Update | 0x00040000 | 192KiB | 待安装完整镜像 |
| 升级记录 A | 0x00070000 | 8KiB | 原子日志 |
| 升级记录 B | 0x00072000 | 8KiB | 交替提交日志 |
| 保留 | 0x00074000 | 40KiB | 当前不写入，直到 0x0007DFFF |

无 Backup 分区，不保留旧版本回滚。App 只允许写 Update 和记录，Bootloader 可写 App、Update 和记录，均不能擦写 Bootloader。升级镜像必须链接到 App 地址 0x10000，初始 MSP 位于 120KiB SRAM 且 8 字节对齐，复位入口必须是 App 镜像范围内的 Thumb 地址。

主控自身维护请求 ID=0x501、响应 ID=0x581，与远端电机 0x400/0x480 区分。START 只在没有周期控制、普通待确认命令和远端 OTA 时接受；版本必须高于记录中的运行版本。只擦 Update；逐包 CRC、顺序和写后读回校验；VERIFY 检查整镜像 CRC 和向量；ACTIVATE 持久化 STAGED，硬件发送完 ACK 后复位。

Bootloader 在擦 App 前先提交 COPYING，完整拷贝并校验后提交 CLEAN。双记录先写正文、读回，再写最后 16 字节提交标志，断电保留上一份有效记录；COPYING 状态重启后从完整 Update 重新拷贝。上传中断且尚未激活时，App 未被修改，上传进度不持久化，需要重新 START/ERASE。已安装 Update 保留至下一次升级，可重装同一已安装镜像，不提供旧版本回滚。Update 损坏且 App 已擦除时只能 SWD 修复；Bootloader 本身不提供 CAN 下载服务。

## 编译、首次烧录与验证

1. 用 Keil ARMCLANG V6 编译 `Project/MDK/X2MCXA175.uvprojx` 的 Debug 或 Release；App 输出位于 `debug/` 或 `release/`。
2. 编译 `Bootloader/MDK/MCXA175_Bootloader.uvprojx`；输出 `Bootloader/MDK/debug/MCXA175_boot.bin`。
3. 运行 `python Tools/merge_factory.py`，生成 `Project/MDK/factory_master.bin`。首次烧录必须同时有地址 0 的 Bootloader 和地址 0x10000 的 App；不能把 App BIN 烧到 0。
4. 首次部署新分区时，清除旧 App 残留及两份升级记录，确保 App 剩余空间为擦除值 0xFF。Keil 选择已连接的 CMSIS-DAP，首次擦除后烧录合并 BIN 到 0；后续分别加载两个带地址的 ELF/HEX 也可。
5. 完整升级生成独立 App BIN，更新 `OTA_FIRMWARE_VERSION` 并保持链接地址不变；不要向 OTA 发送 factory BIN 或 Bootloader BIN。

### 一键 SWD 工厂烧录

```powershell
.\Tools\flash_mainboard_swd.ps1 -Factory
```

工厂模式默认用 Keil 重新编译 Bootloader 和 App Release，再写入 `0x00000` 和 `0x10000`，将两个分区的未使用空间填为 `0xFF`。脚本读取 `OTA_FIRMWARE_VERSION`，按实际 App BIN 长度计算 CRC32，在 `0x70000` 和 `0x72000` 写入两份启动记录。写入前备份原 Bootloader、App 和启动记录，逐段读回一致后复位检查 App 待机。Update 区和保留区保留原内容。若复位后面板熄灭，按脚本提示长按 M 开机。

Keil 位于自定义目录时可用 `-Keil <UV4.exe 路径>` 指定。已有与源码版本匹配的两份 BIN 时，可直接指定 `-BootImage` 和 `-Image`；加 `-CheckImage` 只检查现有镜像并显示版本和 CRC，不编译、不访问探针。省略 `-Factory` 时沿用日常 App 更新流程。

主机回归：`powershell -ExecutionPolicy Bypass -File Tests/Protocol/run_host_tests.ps1`，需要 Visual Studio C++ Build Tools 和 Windows SDK。模拟 Flash 检查 ACK 超时与序号、参数响应、周期跨毫秒计数回绕、CRC、远端 OTA、主控本地 OTA、重复包幂等、末包填充、提交中断以及拷贝各步中断后的恢复。

新分区固件尚需实机验证：冷启动从 Bootloader 进入 App、完整 OTA 后版本更新，以及 Update 已校验后在擦除/拷贝期间断电再启动。主机测试模拟 Flash 返回失败，不替代物理断电和 Flash ROM 驱动的硬件验证。代码遵循本工程的类型、大括号、作用域和中文注释规则，尚未执行商业 MISRA 静态分析或认证。



## Mainboard register service

See [register map, brain takeover handshake and desktop monitor](Docs/mainboard_registers.md).
Run `python Tools/mainboard_monitor.py` after installing `Tools/requirements-mainboard.txt`.
