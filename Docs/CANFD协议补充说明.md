# CAN FD 协议 V1.0.1 补充与勘误

## 17.1 适用范围与勘误

本补充适用于主控与 Node 1..63 从设备的 CAN FD 通信，以及 MCXA175 主控自身升级。与 V1.0.0 冲突时以本补充为准。Production 1.0.0.78 的关节角快帧与运行时置零见本页对应小节。

本工程实现主控发送命令、接收反馈和远端升级发送，不实现电机控制环或电机接收状态机。主控自身升级服务是独立维护服务，不作为电机节点。

仲裁速率 1Mbit/s，数据速率 5Mbit/s，11bit 标准数据帧，CAN FD+BRS，小端。原表将“DLC”与字节长度混用：长度 8/16/20/24/32/48/64 的真实 DLC 为 8/10/11/12/13/14/15。

原 6.5/6.6 节标题命令字颠倒；以字段表和示例为准：MIT=0x06，急停=0x05。急停 ID=0x080+Node，长度 8，Flags=0x08；广播急停 Flags=0x0A。

Node 0 仅用于广播控制，Flags.bit1 必须置位、bit0 ACK 请求必须清零，接收方不回复。参数与 OTA 不广播。Flags.bit0=ACK，bit1=广播，bit2=周期，bit3=急停，其余为 0。

普通命令 Seq 按每节点独立递增，16bit 回绕；重试使用完全相同的 Seq 和内容。接收方应缓存最后成功请求及响应，重复相同请求只重发响应，不重复执行。相同 Seq 不同内容拒绝；比较采用半区间规则，delta=1..32767 为新请求。急停 Seq 可为 0，不受普通事务等待约束。

速度命令示例采用 100 ms 控制超时，持续控制的发送周期须短于超时。MIT 的电机侧固定看门狗为 40 ms。周期控制通常依据状态反馈确认，普通状态命令支持 ACK 和按原序号重试。状态快照带有主控接收时间戳，业务层据此判断设备离线。

`Task/Src` 与 `Task/Inc` 分别保存 LED、CAN 发送、CAN 接收解析任务的独立 `.c/.h` 文件。CAN 接收任务在调度器启动后初始化外设，再创建发送任务；初始化时创建 32 帧 FreeRTOS 接收队列，接收中断通过 xQueueSendFromISR 复制整帧入队，接收任务通过 xQueueReceive(portMAX_DELAY) 阻塞出队并解析，不再按 5ms 轮询。队列满时累计 g_canfd_app_status.rx_queue_overflows；有限队列与硬件邮箱仍需实板突发流量压测，不能承诺任意负载下零丢帧。收发任务及状态查询通过应用层互斥锁串行访问协议与 OTA 状态；跨任务控制继续使用 `CANFD_AppSubmit`、`CANFD_AppStopCycle` 和 `CANFD_AppGetNode`。启动周期命令可通过这些接口修改或停止，停止后不会自动重新注册；进行 OTA 前应先停止相关周期控制。10ms 为正常运行时的任务周期，总线拥塞、Bus-Off 恢复或 Flash 操作可能延迟实际发送。

### 快速反馈中的关节角与负载

快速反馈使用标准 CAN ID `0x200 + Node`、CAN FD+BRS、DLC 12（24 字节），反馈窗口内约每 5 ms 发送。Production 1.0.0.78 起使用命令字 `0x33`，旧版和 FCT 使用 `0x30`。

| 字节 | 编码 | 主控使用方式 |
|---|---|---|
| 4～7 | 小端 i32，0.001 rpm/LSB | 转子速度，按减速比和左右轴向换算为关节速度 |
| 8～11 | 小端 i32，0.001°/LSB | `0x33` 为关节机械角，`INT32_MIN` 表示无效。有效角度做单位和左右方向换算，左取反、右同向。旧 `0x30` 的转子角保留作诊断。 |
| 22～23 | 小端 u16 | bit15 为有效位，bit14～0 为有符号 15 位补码，0.01 N·m/LSB |

Production 1.0.0.76 在 `0x30` 中开始上报负载，`0x33` 沿用同一字段。`0x8000` 表示有效的零负载，`0xFF06` 表示 −2.50 N·m，`0x0000` 表示无效。慢速状态 `0x31` 沿用原布局。

主控通过 `CANFD_AppGetNode()` 读取 `load_torque_cnm`、`load_torque_valid` 和 `fast_received_ms`。每侧按节点保存原轴向符号。接收有效位为零的快帧、节点重启、锁存级故障或快帧满 30 ms 未更新时，主控清除负载有效标记。该值是含传动摩擦的关节端估计量，供主控遥测读取。

### 长按 M＋「+」双侧关节置零

双电机禁能且两侧静止时，同时按住 M 和「+」约 2 秒。主控分别以标准 CAN FD+BRS 向左右节点发送单播状态命令，DLC=8。示例中的序号按各节点的会话独立分配。

```text
左侧 Node 1 请求  0x101  01 01 12 00 04 00 00 00
左侧 Node 1 ACK   0x181  20 01 12 00 02 00 00 00
右侧 Node 2 请求  0x102  01 01 08 00 04 00 00 00
右侧 Node 2 ACK   0x182  20 01 08 00 02 00 00 00
```

电机端要求 PWM 关闭、ADC 已校准、无故障且无 OTA 或维护任务，编码器已就绪且样本不超过 10 ms，关节速度绝对值不超过 1 rpm。电机收到 `Action=4` 后更新其 RAM 零点，成功 ACK 回显命令 `0x01`、原序号、禁能状态 `0x02` 和结果 `0x00`。允许原样重传，重复成功请求只重新应答。

主控在 350 ms 内检查双侧匹配的成功 ACK，以及各自 ACK 后到达的新鲜 `0x33`。两侧均须保持禁能和静止，关节角位于 ±1° 内，才置主控寄存器 `0x002C=1` 并提示成功。任一侧拒绝、反馈缺失或超时会使本次确认失败，主界面不会自动启动强力模式。主界面确认成功后还需等有效姿态和双侧静止，等待上限为 3 秒。模式菜单内只执行置零。任一电机重启会撤销确认。

运行时零点供电机的关节快帧和 MIT 位置使用，断电后清除。工装保存安装零位使用电机寄存器 `0x01C6` 写入 `uint32(2)`，以 `0x01CB=2` 和 `0x01CC=0` 确认完成。

## 17.2 参数响应及 DataType

参数响应 ID=0x3C0+Node，长度 16。字段：Data[0] 原命令字；[1] Result；[2..3] 原 Seq；[4..5] ParameterID；[6] DataType；[7] Length；[8..15] Value，未使用字节填 0。

READ(0x10) 成功必须回复完整参数响应，主控不得仅凭普通 ACK 完成读取。错误可回复相同参数响应且 Length=0，也可使用普通 NACK。WRITE(0x11)、SAVE(0x12)、DEFAULT(0x13) 使用 0x180+Node 普通 ACK/NACK。当前主控解析读取响应并构造读写/保存命令，不保存电机参数实体。

DataType 固定编号：1=uint8，Length=1；2=int16，Length=2；3=uint16，Length=2；4=int32，Length=4；5=uint32，Length=4；6=IEEE754 float32，Length=4；7=uint64，Length=8；8=int64，Length=8。多字节值小端。成功响应长度必须与类型一致，其余类型保留，不允许静默猜测。

SAVE/DEFAULT 长度 8：通用头 Data[0..3]，Data[4..7] 确认值 0xA55A5AA5，小端 A5 5A 5A A5。用于避免误执行，不属于认证。

错误码沿用原通用错误表 0x00..0x0E；参数响应 Result=0 为成功。主控只保存 Value 原始字节及类型，业务按类型转换，不通过指针强制转换未对齐缓冲区。

示例：Node 1 读取 uint32 参数 0x0012，Seq=0x0020，值 42。请求 ID=0x381：10 01 20 00 12 00 00 00。响应 ID=0x3C1：10 00 20 00 12 00 05 04 2A 00 00 00 00 00 00 00。

## 17.3 OTA 通用定义

远端电机升级请求 ID=0x400+Node，响应=0x480+Node。主控自身维护请求固定 0x501，响应固定 0x581，字段一致。主控不会将收到的 0x400+Node 请求当成电机升级请求处理。

通用头：Data[0] Cmd；[1] Flags；[2..3] Seq；[4..7] SessionID。Session 为非零 uint32，发送端为每次新升级生成新值。除 DATA 外 Flags 固定 0x01；DATA 的 byte1=0，仍必须逐包等待 OTA ACK。

分包固定最多 48 个有效字节。DATA 总长度 64；[8..11] BlockIndex 从 0 连续递增；[12..13] DataLength；[14..61] 数据，不足 48 字节填 0；[62..63] CRC16 小端。CRC16 覆盖 [4..61] 固定 58 字节，包括 Session、块号、长度和填零。

CRC16 为 CCITT-FALSE：poly=0x1021，init=0xFFFF，RefIn=false，RefOut=false，XorOut=0。校验向量 ASCII 123456789 的 CRC16=0x29B1。

整镜像 CRC32 为 IEEE：poly=0x04C11DB7，反射实现常数 0xEDB88320，init=0xFFFFFFFF，RefIn/RefOut=true，XorOut=0xFFFFFFFF。123456789 的 CRC32=0xCBF43926。只覆盖 ImageSize 个实际镜像字节，不包括 CAN 填零或 Flash 写入的 0xFF 对齐字节。

BlockCount=ceil(ImageSize/48)。末包长度为剩余字节，1..48；非末包必须为 48。Seq 在会话内随新命令递增；重试原 Seq 和原数据不变。主控发送实现一次一个远端升级会话，镜像源先完成 CRC32 检查。

## 17.4 OTA 命令完整格式

START Cmd=0x60，长度32。通用头[0..7]；[8..11] ImageSize；[12..15] ImageCRC32；[16..17] BlockSize=48；[18..19] BlockCount；[20] major；[21] minor；[22] patch；[23] ImageFlags=0；[24..31] 保留=0。版本等价于 0x00MMmmpp。

ERASE Cmd=0x61，长度8，仅通用头。只擦除 Update 分区，不擦 App、Bootloader 或升级记录。必须在 START 成功后、第一数据块前执行。

DATA Cmd=0x62，长度64，采用上一节格式。接收方检查会话、块号、长度、CRC16 和预期状态，写入后读回。已成功请求重复不再次写 Flash。

VERIFY Cmd=0x63，长度16。通用头；[8..11] ImageSize；[12..15] ImageCRC32。必须收到完整 BlockCount；重新读取 Flash 检查 CRC32、向量和镜像范围。未通过不得激活。

ACTIVATE Cmd=0x64，长度8，仅通用头。必须 VERIFY 成功，先持久化待安装记录，硬件发完 ACK 后复位。接收 ACK 仅代表接受激活，不代表新固件已成功启动。

QUERY Cmd=0x65，长度8，仅通用头。成功响应的 BlockIndex 返回接收方下一个预期块号；不修改会话，不执行擦除。无活动会话回复 NACK。当前主控发送端只在已建立会话、下一命令尚未首发时允许查询，查询后继续原步骤。

ABORT Cmd=0x66，长度8，仅通用头。终止未激活会话，不修改 App，不清除已保存运行版本。ACTIVATE 进入待复位后不接受 ABORT。重新升级须新 Session、START、ERASE。

## 17.5 OTA 响应及失败处理

OTA_ACK=0x70，OTA_NACK=0x71，长度16。Data[0] 响应字；[1] 原命令字；[2..3] 原 Seq；[4..7] 原 Session；[8..11] BlockIndex；[12] Result；[13..15] 保留=0。

DATA 响应块号为已处理的请求块号；QUERY 响应块号为下一个预期块号；其他命令成功响应块号为 0。发送方必须匹配响应 ID、命令、Seq、Session，并对 DATA 匹配块号。格式错误、错会话或迟到响应不能推进状态。

OTA Result 沿用原表：0=成功；1=Session 无效；2=序号/块号错误；3=分包 CRC16 错误；4=Flash 擦除失败；5=Flash 写入/读回失败；6=整镜像 CRC32 错误；7=版本拒绝；8=签名错误（保留，当前不支持签名）。新增9=格式/向量/范围错误；10=状态不允许；11=忙；12=不支持命令。未定义值保留。主控本地结果 0xFF 表示源读取、超时或本地格式失败，不发送为远端 Result。

远端发送端逐帧超时 500ms，首发加最多 5 次重试。主控自身 PC 工具默认 1s，可容纳完整分区擦除最坏耗时。接收方允许同一成功请求重复响应，但相同序号不同内容必须拒绝。对 NACK 不盲目推进；当前主控 OTA 状态机直接报告失败，由业务决定重启新会话。

远端 ACTIVATE ACK 后等待 0x280+Node 的新版本慢状态最多 5s，才判升级完成。主控自身升级 ACK 后应实机验证重启和运行版本；维护工具不会把激活 ACK 宣称为启动成功。

CRC 只检查传输完整性；ImageFlags=0，不支持签名、加密或身份认证。涉及签名的能力位保留，不能据此声称镜像来源已认证。

## 17.6 主控自身分区与恢复约定

MCXA175 可用程序 Flash=504KiB。Bootloader：0x00000/64KiB；App：0x10000/192KiB；Update：0x40000/192KiB；记录 A：0x70000/8KiB；记录 B：0x72000/8KiB；0x74000..0x7DFFF 保留40KiB。无 Backup 分区、无旧版本回滚。

App 镜像须链接到 0x10000。初始 MSP 必须位于 0x20000000 之上至 0x2001E000 且8字节对齐；复位向量须是 App 有效镜像范围内的 Thumb 地址。ImageSize 为独立 App BIN 长度，不含 Bootloader。

START 仅在主控无周期控制、普通待确认事务和远端 OTA 时接受。版本须严格高于当前持久化版本。接收方只擦写 Update；每48字节数据块按16字节写粒度向上对齐，末尾 Flash 填0xFF。协议 CRC 仍只覆盖有效镜像字节。

状态 CLEAN=0、STAGED=1、COPYING=2。ACTIVATE 提交 STAGED 后复位；Bootloader 再验证 Update，提交 COPYING 后才擦 App，完整拷贝并校验后提交 CLEAN。任何拷贝中断重启从 Update 重新开始，不依赖已写 App 内容。

上传进度不持久化，激活前断电后重新 START/ERASE，原 App 继续有效。已安装 Update 保留至下次升级，可恢复同一安装版本的 App 损坏，不保存旧版本。当 App 已被擦除而 Update 也损坏时，Bootloader 停留，通过 SWD 恢复。

Bootloader 为裸机，负责记录、校验、拷贝和跳转，不实现 CAN 在线下载。首次部署先清除旧布局及记录，同时烧录地址0的 Bootloader 和地址0x10000的 App。工厂合并 BIN 用0xFF补齐整个 App 分区，首次启动建立整分区 CRC 基准。

## 17.7 升级记录原子格式

每份记录占128字节，各自独占8KiB扇区，显式小端序，不写入 C 结构体原始布局。记录 Magic=0x4F544131，Schema=2。两个扇区交替写入，Sequence 按32bit半区间比较选择最新有效记录。

偏移0 Magic；4 Schema；8 Sequence；12 State；16 ActiveSize；20 ActiveCRC32；24 ActiveVersion；28 CandidateSize；32 CandidateCRC32；36 CandidateVersion；40 Session；44 Attempts=0；48..107 保留0；108 RecordCRC32（覆盖0..107）；112 Commit=0x434F4D54；116 Commit取反；120..127 保留0。

提交顺序：擦非当前扇区→写0..111正文→读回比对→独立写112..127提交单元→读回比对。启动只接受 Magic/Schema、范围、CRC、提交值和反码都正确的记录。写入中断时旧扇区保持有效，不能提前擦旧记录。

STAGED 状态 Update 验证失败且原 App 完整时，取消待安装标记继续原 App；COPYING 状态 Update 验证失败时不得启动不完整 App。App 的擦除必须严格发生在 COPYING 持久化成功以后。

首次无记录时，仅允许向量有效的工厂 App 建立 CLEAN 记录，版本来源 OTA_FIRMWARE_VERSION（初始1.0.1）。升级版本来自 START 和安装记录；发布时须同步修改固件版本宏。

## 17.8 联调流程与工具

主机回归脚本：Tests/Protocol/run_host_tests.ps1。运行真实协议、存储和 Bootloader 流程；Flash 使用仅允许1变0的模拟实现，并注入记录提交、App 擦除、拷贝和最终记录提交失败。测试不连接、不烧录设备。

首次镜像合并：python Tools/merge_factory.py。生成 Project/MDK/factory_master.bin，烧录起始地址0；首次部署清除记录区。正常 OTA 只使用 Project/MDK/debug/X2MCXA175.bin 或 Release 独立 App BIN。

仅生成自身升级帧：python Tools/canfd_ota.py Project/MDK/debug/X2MCXA175.bin --version 1.0.2 --session 0x12345678 --dry-run frames.json。此操作不连接总线；固件版本宏应与发布版本一致。

实际发送：在上述命令中去掉 --dry-run，增加 --interface 驱动后端 --channel 通道。需要 python-can 和具备 CAN FD+BRS 的适配器驱动；不假设设备的串口命令格式。向远端发送加 --target motor --node 1；主控自身使用默认 --target self。

实机验收应验证：断电冷启动；普通命令 ACK 和反馈；节点 1、2 的零速度报文周期 10ms；完整 OTA 与新版本运行；START/ERASE 后断电原 App 仍可启动；STAGED/COPYING 后断电自动重拷贝。没有签名认证或回滚功能，不能把 CRC 成功等同于来源认证，也不能把模拟断电测试等同于物理验证。
