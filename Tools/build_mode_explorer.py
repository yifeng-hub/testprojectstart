"""Build the offline mode knowledge base from the current repository snapshots."""
from pathlib import Path
import argparse
import hashlib
import json
import re

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "Docs" / "mode-explorer"


def read_text(path):
    raw = path.read_bytes()
    for encoding in ("utf-8-sig", "cp936"):
        try:
            return raw.decode(encoding)
        except UnicodeDecodeError:
            pass
    return raw.decode("utf-8", errors="replace")


def rows(*items):
    return [list(item) for item in items]


def make_mode(key, code, name, english, family, summary, **extra):
    return dict(id=key, code=code, name=name, english=english, family=family, summary=summary,
                status="算法已提取 · 业务链未完整接通", tone="amber", **extra)


def gait_mode(soft):
    key, name = ("soft", "柔和模式") if soft else ("strong", "强力模式")
    return make_mode(key, 1 if soft else 0, name, "SOFT" if soft else "STRONG", "动态步态",
        "与强力共用步态核心，降低挡位力矩上限，并增加下压渐入。" if soft else "根据左右步态、触发摆角与时间包络生成交替助力。",
        features=["角差与速度差切相", "触发时锁存摆角", "时间包络先升后降", "转向 / 爬楼修正"],
        aliases=["MODE_SOFT" if soft else "MODE_STRONG", "Ktime", "walk_torque_time_k", "角差增益", "步态", "时间包络", "damping"],
        inputs=rows(("位置 / 速度", "双侧 deg / rpm", "快状态不老于 30 ms；轴位置、零位与方向仍需确认"),
                    ("IMU / 识别", "世界角速度、姿态类别", "参与转向、爬楼；当前生产链未完整接入"),
                    ("配置", "挡位、最大力矩", "最大力矩与旧挡位公式存在低上限边界问题"),
                    ("穿戴标记", "probe_active", "主动探测时阻止正常步态切相")),
        steps=[
            ["01 · 建立相对运动量", "dq=右角−左角；dv=右速−左速。dv 在 [-1,1] rpm 内置零。使用左右较小的关节角计算切相速度阈值。"],
            ["02 · 识别左右切相", "当前相位持续超过 0.3 s 且未探测时：相位0在 dq<0、dv>阈值时转相位1；相位1在 dq>0、dv<负阈值时回相位0。角差阈值目前为0。"],
            ["03 · 锁存本步幅度与时长", "记录触发角度/角差并限制跨步跳变；计时清零，按触发关节角计算上升时刻 t1 和结束时刻 t2。不是每周期重新追踪同一个峰值。"],
            ["04 · 计算主体乘积", "挡位角差增益 × 锁存角差幅值 × 当前位置修正 × 时间包络 × 零角差衰减 × 摆角幅度修正。柔和还乘 down_t_k。这些项有多处共享角度输入，并不相互独立。"],
            ["05 · 分配左右力矩", "相位1主算右侧，左侧取反；相位0主算左侧，右侧取反。强力再将主侧乘 strong_k，当前默认1。该方向仍是算法坐标。"],
            ["06 · 全局修正与最终发送", "主体先乘转向衰减和爬楼倍率，再加本侧 rpm/20（限制到±0.4 N·m）。随后执行器处理物理限幅、变化量、死区及方向；穿戴可覆盖正常意图。"]],
        formulas=[
            ["主体力矩", "Tbase = Kgear × Atrigger × Kposition × Ktime × Kzero × Kangle", "柔和再乘 down_t_k；固定为1的占位项已从此示意公式消去，但原代码仍保留。"],
            ["时间包络", "Ktime = t/t1  (t≤t1)；(t−t2)/(t1−t2)  (t1<t≤t2)；0  (t>t2)", "它给本次助力规定起落与有效期。t1/t2 触发时锁存；S2 上升分母有 0.001 s 下界防护。"],
            ["本模式幅值候选", "4 + (g−1) × (M−4)/7" + (" − 2 N·m" if soft else " N·m"), "最终还取配置物理上限；M<4 时挡位单调性不成立，柔和甚至可能归零。"],
            ["最终原始意图", "Traw = Tbase × Kturn × Kclimb + clamp(rpm/20, −0.4, 0.4)", "主体包络归零不等于最终发送值瞬间清零；附加项、执行器历史及仲裁仍需分别考察。"]],
        states=rows(("相位 0", "左主侧计算", "当前相位持续>0.3 s且未探测时，dq<0 且 dv>阈值则转相位1"),
                    ("相位 1", "右主侧计算", "当前相位持续>0.3 s且未探测时，dq>0 且 dv<−阈值则转相位0"),
                    ("探测活动", "不允许正常切相", "穿戴模块可接管输出，正常模式并非直接发电机帧")),
        parameters=rows(("walk_torque_k", "0.2…0.9 N·m/deg", "有效", "挡位对应角差转力矩增益"),
                        ("walk_angRL_min / max", "本步锁存角差，deg", "有效", "幅度信息，与摆角修正共享输入"),
                        ("walk_torque_correct_k", "约0.3…1", "有效", "根据当前角差相对对侧锁存幅度修正"),
                        ("walk_torque_time_k", "0…1", "有效", "先升后降的时间包络"),
                        ("walk_torque_damping_k", "0…1", "条件生效", "角差阈值为0，实际要求左右角度恰好相等并持续；不是反馈KD"),
                        ("ang_abs_mean_k", "触发摆角综合系数", "有效", "不是旧的 ang_abs_mean 均值"),
                        ("down_t_k", "0.2…1", "有效" if soft else "本模式不用", "柔和的5…10 deg下压渐入"),
                        ("walk_torque_time_k1 / ang_vel_* / vel_abs_k", "1", "固定为1", "保留在代码中，但当前不调节结果"),
                        ("Weaken_downward_pressure_* / walk_torque_y_vel_abs_k", "旧计算链", "未用于输出", "部分结果被覆盖或没有力矩消费者")),
        issues=["N-03", "N-04", "N-05", "N-06", "N-14", "O-04", "O-05"],
        questions=["角差必须恰好等于0，还是应有经过标定的零区与滞回？", "同一组摆角同时影响幅值和包络，是否有逐项消融与标定证据？", "切换模式/探测时，最终发送值允许怎样过渡？"],
        requirements=["C-GAIT-01", "C-GAIT-06", "C-GAIT-09", "P-OUT-02"],
        sources=["Application/Src/Control/mode_gait.c", "Application/Src/Control/mode_prepare.c", "Application/Src/Control/mode_control.c", "Application/Src/Control/mode_actuator.c"],
        lab="gait", soft=soft)


def pulse_mode(adjust):
    return make_mode("adjust" if adjust else "small", 3 if adjust else 7,
        "微调模式" if adjust else "小步模式", "ADJUST" if adjust else "SMALL", "脉冲助力",
        "在小步触发与正弦段基础上，为左右主侧分别加入独立增益。" if adjust else "检测一侧动作，输出一段有起止时间的正弦助力。",
        features=["五点带符号滤波", "同侧重复触发限制", "90%周期有效助力", "左右独立增益" if adjust else "对侧30%反向配合"],
        aliases=["MODE_ADJUST" if adjust else "MODE_SMALL", "little_step_timer", "half_T", "正弦", "重复触发", "微调" if adjust else "小步"],
        inputs=rows(("双侧运动", "deg / rpm", "触发主要依赖带符号加权速度和逐样本速度差"),
                    ("IMU", "世界X角速度 rad/s", "对侧动作且大于0.125时，可触发提前结束；现校验还额外要求其他世界特征有效"),
                    ("配置", "T=0.1…5 s，挡位1…8", "微调额外读取左右增益，范围0…4")),
        steps=[
            ["01 · 进入等待", "little_step_start_timer 累计约1 s后才开始该模式滤波。这个等待不是预先填充五点窗口，窗口仍从零状态开始。"],
            ["02 · 更新动作特征", "rpm 转 rad/s，速度与逐样本差分别做5点点积。速度权重总和−0.64；差值特征另乘10，不能直接叫作物理加速度。"],
            ["03 · 接受候选触发", "主候选侧加权速度>0.3、差分指标>−0.1，对侧加权速度<0。RESET 中只有 |dv|<20 rpm 才累计等待 timer，≥0.3 s后允许同侧再次触发，否则需换侧。"],
            ["04 · 计时器切换含义", "接受触发把 little_step_timer 清零，下一周期开始它才表示正弦段时间。start_timer、timer、T、H 含义不同，不能仅凭 little_step 名称判断模式。"],
            ["05 · 生成双侧力矩", "H=0.9T。主侧按负半正弦计算，另一侧是主侧的−0.3倍。" + ("主侧再乘本侧独立增益，另一侧根据放大后的值配合。" if adjust else "没有微调模式的左右独立倍率。")],
            ["06 · 结束或提前复位", "timer≥H 时算法意图清零；≥T时回RESET。超过0.4 s且出现对侧动作与IMU条件，也可提前清零复位。实际发送仍经过执行器。"]],
        formulas=[["主侧正弦", "Tmain = −A × sin(πt / (0.9T))" + (" × gain_side" if adjust else ""), "有效段以外算法意图归零；原挡位候选幅值A=g N·m，最终另取物理限值。"],
                  ["配合侧", "Tother = −0.3 × Tmain", "这是算法坐标，右电机报文力矩还会取反。"],
                  ["时间例子", "T=1.2 s → H=1.08 s → 剩余0.12 s原始意图为零", "half_T 是历史命名，实际为90%周期，不是一半。"]],
        states=rows(("ENTER", "进入约1 s等待", "只累计start_timer；该模式滤波还未更新"),
                    ("RESET", "等待候选动作", "timer=连续低相对速度时间，不是无条件冷却时间"),
                    ("LEFT / RIGHT", "对应侧为主力矩", "timer=距接受触发后的正弦段时间"),
                    ("结束", "H清力矩、T复位", "对侧动作可提前结束；保持上次触发侧用于重复触发限制")),
        parameters=rows(("little_step_start_timer", "约1 s", "有效", "进入等待"),
                        ("little_step_timer", "每次+0.01 s", "有效", "同一变量在RESET和助力阶段承担不同语义"),
                        ("little_step_end_T / half_T", "T / 0.9T", "有效", "两项是时长参数，不是两个计时器"),
                        ("left_increment_k / right_increment_k", "0…4", "有效" if adjust else "本模式不用", "只在微调模式放大本侧主力矩"),
                        ("world_gyro_x", ">0.125 rad/s", "条件生效", "助力>0.4 s时参与提前结束")),
        issues=["N-06", "N-09", "N-10", "N-16", "O-10"],
        questions=["重复触发应限制距上次触发的时间，还是连续低相对速度时间？", "进入等待应真正预热滤波，还是等待结束后才采样？", "H时刻要求原始意图还是最终报文立即归零？"],
        requirements=["C-STEP-01", "C-STEP-03", "C-STEP-04", "C-STEP-06"],
        sources=["Application/Src/Control/mode_adjust.c" if adjust else "Application/Src/Control/mode_small.c", "Application/Src/Control/mode_prepare.c", "Application/Src/Control/mode_actuator.c"],
        lab="pulse", gain=adjust)


def weak_mode(left):
    return make_mode("leftweak" if left else "rightweak", 4 if left else 5,
        "左偏弱模式" if left else "右偏弱模式", "LEFTWEAK" if left else "RIGHTWEAK", "跨侧助力",
        ("右侧动作触发，等待正向运动后，延迟辅助左侧。" if left else "左侧动作触发，等待正向运动后，延迟辅助右侧。"),
        features=["共用 mode_weak 核心", "对侧动作触发", "0.2T延迟", "85%周期正弦段"],
        aliases=["MODE_LEFTWEAK" if left else "MODE_RIGHTWEAK", "weak_step_flag", "偏弱", "偏瘫", "不对称", "delay"],
        inputs=rows(("触发侧", "右侧" if left else "左侧", "滤波速度阈值为" + ("0.25" if left else "0.5")),
                    ("对照侧", "左侧" if left else "右侧", "加权速度<0.1；不是原始rpm直接比较"),
                    ("配置", "挡位、周期T、物理上限", "其余策略左右共用；当前统一校验器仍要求IMU")),
        steps=[
            ["01 · 进入与滤波", "进入约1 s后更新双侧五点窗口。两种模式只有侧别与触发阈值配置不同，不再维护两份波形代码。"],
            ["02 · 跨侧候选触发", ("右" if left else "左") + "侧加权速度>" + ("0.25" if left else "0.5") + "，差分指标>0.2，同时对侧加权速度<0.1。接受后锁存触发相位并清计时。"],
            ["03 · 等待原始速度正向", "候选触发后不立即出力，等待触发侧原始速度>0。当前没有该等待的独立最长时限。"],
            ["04 · 延迟段", "满足正向运动后累计0.2T延迟，期间两侧意图为零；进入ASSIST时再次清计时，下一周期才推进正弦段。"],
            ["05 · 跨侧助力", ("左" if left else "右") + "侧为主，−A×sin(πt/(0.85T))；另一侧取−0.25倍。有效段结束清零，完整助力计时到T复位。"],
            ["06 · 再次触发处理", "助力计时>0.4 s后再次满足候选可复位；这个分支当周期保留已经算出的力矩，下一周期清除。总响应时间还包括等待及延迟。"]],
        formulas=[["等待后的延迟", "tdelay = 0.2T", "正向运动等待时间没有固定值，不包含在T中。"],
                  ["主助力段", "Tmain = −A × sin(πt/(0.85T))；Tother = −0.25Tmain", "这里t从延迟结束后重新计时；主侧为" + ("左侧。" if left else "右侧。")]],
        states=rows(("RESET", "等待跨侧动作", "满足候选后进入触发侧相位"),
                    ("WAIT_FORWARD=0", "等待触发侧原始速度>0", "无独立超时；不应误称为固定延迟"),
                    ("DELAY=1", "计时至>0.2T", "零意图，随后计时清零"),
                    ("ASSIST=2", "正弦助力", "H=0.85T清零，T复位；可再次触发提前复位")),
        parameters=rows(("trigger_threshold", "0.25" if left else "0.5", "有效", "左右保留不同标定值；是否有实验依据待确认"),
                        ("WEAK_DELAY_FRACTION", "0.2", "有效", "延迟比例"),
                        ("WEAK_ACTIVE_FRACTION", "0.85", "有效", "正弦有效段比例"),
                        ("WEAK_COUNTER_TORQUE_RATIO", "−0.25", "有效", "配合侧比例"),
                        ("weak_step_flag", "0/1/2", "有效", "等待/延迟/助力状态")),
        issues=["N-06", "N-09", "N-10", "N-16"],
        questions=["左右0.25/0.5差异有无标定依据？", "等待正向运动最长多久，应怎样取消？", "再次触发时是否应同周期清力矩？"],
        requirements=["C-WEAK-01", "C-WEAK-02", "C-WEAK-03", "C-WEAK-05"],
        sources=["Application/Src/Control/mode_weak.c", "Application/Src/Control/mode_prepare.c", "Application/Src/Control/mode_actuator.c"],
        lab="weak", assistLeft=left)


def extra_modes():
    return [
        make_mode("exercise", 2, "锻炼模式", "EXERCISE", "特殊模式", "原版使用速度阻尼；当前正常纯力矩规则下，旧阻尼并未保留。",
            features=["原KD随挡位增加", "原前馈力矩为零", "S2返回有效零力矩"], aliases=["MODE_EXERCISE", "锻炼", "阻尼", "duanlian_k", "KD"],
            inputs=rows(("原版", "速度反馈与挡位", "KD参与电机控制律，还须核实旧KP字段含义"), ("当前S2", "统一有效输入", "配置被接受，但不产生旧阻尼")),
            steps=[["01 · 原版挡位参数", "1…8挡把 duanlian_k 设为0.25…2.0，左右前馈力矩清零，左右KD相同。"], ["02 · 当前传输约束", "正常模式MIT仅发力矩，四项为0，因而原非零KD不再发送。"], ["03 · 当前计算结果", "run_active 不为锻炼新增力矩，保持准备阶段清零结果。valid=true仅代表数值有效，不代表原锻炼功能有效。"], ["04 · 待决方向", "可明确标记该模式不可用，或另设计主控纯力矩阻尼。不能直接把旧KD数值当成T=−Bω的B；单位、延迟和稳定性均不同。"]],
            formulas=[["原版", "Tff,L = Tff,R = 0；KD = 0.25 × g", "实际阻力由旧电机底层控制律决定，不能仅凭该式认定输出端阻力。"], ["当前S2", "MIT(0, 0, 0, 0, 0)", "原阻尼功能尚未实现；不是已经验证的无阻状态。"]],
            states=rows(("配置通过", "选择锻炼编号2", "统一输入校验仍适用"), ("当前运行", "原始意图两侧0", "不恢复原KD")),
            parameters=rows(("duanlian_k", "0.25…2.0", "未用于输出", "仍有旧参数赋值，但当前不发送"), ("Motion_detection_threshold", "旧挡位阈值", "未用于输出", "当前只赋值，无有效消费者")),
            issues=["N-13", "N-10", "O-01"], questions=["纯力矩约束下，锻炼功能暂禁用还是重新设计？"], requirements=["C-EX-01", "C-EX-02", "Q-EX-01"],
            sources=["Application/Src/Control/mode_control.c", "Application/Src/Control/mode_prepare.c", "X1/Core/protocol/TX_usart_motor.c"], lab="exercise"),
        make_mode("ai", 6, "AI 模式", "AI", "选择策略", "根据姿态识别结果选择强力或柔和，本身不生成第三套力矩。",
            features=["强力 / 柔和二选一", "原候选计数40次", "识别生产链尚未接通"], aliases=["MODE_AI", "Ai_mode", "Ai_mode_num", "神经网络", "识别", "40次", "骑行"],
            inputs=rows(("分类结果", "7种旧姿态编号", "当前没有独立分类年龄与置信度"), ("子模式", "STRONG / SOFT", "S2消费ai_mode，非法子模式被拒绝")),
            steps=[["01 · 旧识别链", "IMU/电机特征进入网络，旧后处理目标节奏约30 ms。代码不能证明模型识别准确率。"], ["02 · 连续候选累计", "步行、上楼、缓慢上楼、骑行均属于强力候选；这些类别之间变化不清计数。累计40次后设置强力，约1.2 s还不含模型窗口延迟。"], ["03 · 非候选结果", "站立、散步、下楼等结果立即清候选计数并选择柔和。未满40次时保持先前子模式，旧默认柔和。"], ["04 · 当前S2选择", "ModeControl_Step 读取外部ai_mode并转到gait核心。内部实际强/柔变化时复位上下文；没有在本模块实现旧网络与完整40次生产链。"]],
            formulas=[["选择规则", "候选连续次数≥40 → STRONG；非候选 → SOFT；不足40 → 保留前值", "旧识别任务持续运行，不等于进入AI后才开始从零计数。"], ["力矩来源", "T_AI = T_selected_gait", "骑行识别选择强力，并不代表独立骑行控制算法。"]],
            states=rows(("候选累计", "0…39", "保持此前Ai_mode"), ("候选满足", "40并饱和", "强力"), ("非候选", "清零计数", "柔和")),
            parameters=rows(("Ai_mode_num", "旧40次", "旧版有效", "当前S2没有接通此生产端"), ("ai_mode", "0 / 1", "有效", "当前输入给模式选择器"), ("posture", "7类", "条件生效", "还影响gait爬楼倍率；独立新鲜度缺失")),
            issues=["N-01", "N-14", "O-11"], questions=["低置信度或分类过期时怎么办？", "进入AI是否清候选计数？内部子模式改变允许怎样过渡？"], requirements=["C-AI-01", "C-AI-02", "C-AI-03", "Q-AI-01"],
            sources=["X1/Core/APP/task_mcu.c", "Application/Src/Control/mode_control.c", "Task/Src/mode_control_task.c"], lab="ai"),
        make_mode("demo", 8, "演示模式", "DEMO", "特殊模式", "主控生成左右反相参考角度，再用误差和速度反馈计算力矩。",
            features=["1 s正弦参考", "内部P/D计算", "最终MIT只发力矩"], aliases=["MODE_DEMO", "P/D", "sin_time_s", "正弦位置", "演示"],
            inputs=rows(("关节反馈", "deg / rpm", "公式本身只需双电机反馈"), ("挡位", "内部P/D/力矩限值", "逐周期5%逼近目标"), ("当前统一校验", "IMU等仍必须有效", "这是实现施加的额外依赖，是否合理待确认")),
            steps=[["01 · 参数平滑", "根据挡位选P/D/内部限值，每周期向目标移动5%。初值P=0.05、D=0.06、内部限值6 N·m。"], ["02 · 生成参考角", "中心−30°，幅度50°，周期1 s；左侧加正弦，右侧减正弦。数学参考范围−80…20°不是机械许可范围。"], ["03 · 本地误差控制", "每侧T=P×(参考deg−实测deg)−D×实测rpm。系数沿用旧经验单位，不是直接套用弧度制MIT刚度。"], ["04 · 双重约束", "先限制到内部负载限值，再经全局物理上限、变化量和死区。MIT的KP/KD仍为0，P/D只是主控内部计算。"]],
            formulas=[["参考角", "qref,L = −30 + 50sin(2πt)；qref,R = −30 − 50sin(2πt)", "默认t单位s，周期1 s。"], ["力矩", "T = P(qref−q) − Dv", "q使用deg，v使用rpm；必须保留系数与输入单位的配套关系。"]],
            states=rows(("复位", "相位t=0", "P/D/内部上限恢复初值"), ("运行", "t每次+0.01 s", "达到1 s后回绕；不依赖自然步态触发")),
            parameters=rows(("center / amplitude / period", "−30° / 50° / 1s", "有效", "预设数学轨迹"), ("P / D", "随挡位变化", "有效", "在主控内计算误差力矩"), ("内部限值", "6…20 N·m", "有效", "外面还受配置物理上限约束")),
            issues=["N-02", "N-10", "N-15"], questions=["是否只允许台架进入？新机械允许的参考范围是多少？"], requirements=["C-DEMO-01", "C-DEMO-02", "Q-DEMO-01"],
            sources=["Application/Src/Control/mode_demo.c", "Application/Src/Control/mode_control.c", "Application/Src/Control/mode_actuator.c"], lab="demo"),
        make_mode("empty", 20, "空模式", "EMPTY", "特殊模式", "清正常算法意图，并由S2发起停止；不能与禁用确认或机械静止混为一谈。",
            features=["正常意图清零", "S2停止请求", "不等于停止确认"], aliases=["MODE_EMPTY", "停止", "零力矩", "PWM", "禁用", "空模式"],
            inputs=rows(("请求", "MODE_EMPTY=20", "由配置接口处理停止流程"), ("电机状态", "反馈与停止结果", "发帧成功不证明机械已经静止")),
            steps=[["01 · 旧算法意图", "旧分支将力矩、速度目标与KD清零；发送层仍有独立KP形参，不应据此断言完全无阻。"], ["02 · 当前S2配置", "接受空模式配置后不保持业务armed，进入MB_RequestStop。原始算法模块本身没有产生助力。"], ["03 · 停止闭环", "应区分停止请求、帧提交、执行器确认、使能关闭和机械静止。现有请求/锁定不等于完成全部确认。"]],
            formulas=[["算法意图", "Traw,L = Traw,R = 0", "这是计算层，不等同于电机断电。"]],
            states=rows(("请求空模式", "业务退出", "提交停止流程"), ("停止锁定", "等待明确恢复", "解除通用锁定不自动清穿戴脱离锁存")),
            parameters=rows(("MODE_EMPTY", "20", "有效", "保留旧编号")),
            issues=["N-08", "N-12"], questions=["停止、PWM关闭、使能关闭、静止分别要求哪些证据？"], requirements=["C-IDLE-01", "P-IDLE-01", "P-STATE-04"],
            sources=["Application/Src/Control/mode_control.c", "Application/Src/canfd_app.c", "Application/Src/mainboard_registers.c"], lab=None),
        make_mode("wear", None, "穿戴 / 脱离探测", "WEAR", "独立监督", "通过小力矩、速度目标和KD主动探测脱离；未报警不代表已确认正确穿戴。",
            features=["独立于正常模式", "仅强力/柔和主动探测", "可覆盖速度与KD", "脱离锁存"], aliases=["wear", "KD", "脱离", "绑缚", "integral_nm", "PROBE_FIRST", "穿戴检测"],
            inputs=rows(("实际力矩", "左右N·m+独立时间戳", "S2尚缺真实生产者；不能直接把电流当力矩"), ("运动", "瞬时rpm与50点绝对均值", "均值已丢失方向，标称窗口约0.5 s"), ("正常模式", "STRONG / SOFT及包络", "AI选择强/柔也适用；其他模式没有同等主动探测覆盖")),
            steps=[["01 · 允许与静止判定", "启用且实际强/柔、反馈有效时：双侧|rpm|<2且正常包络恰为0，连续>0.5 s后设置探测活动。"], ["02 · 更新实际力矩均值", "左右各10点平均，数据年龄独立检查。没有真实有效力矩反馈时抑制并停止，不能伪造有效位。"], ["03 · 前馈偏置与积分", "先用上周期速度目标计算I，再推进新目标。低速清I，否则I−=0.0002×(旧目标−滤波速度)，I限±0.5；前馈=−0.5+I。"], ["04 · 两个速度目标", "FIRST目标0.3 rad/s，速度在(0.2,0.4)持续>0.3 s后进SETTLE；目标0.5再等待>0.3 s；CONFIRM在(0.33,0.6)持续>0.3 s后认定脱离。"], ["05 · 取消与锁存", "实际力矩或速度超退出范围会取消；任侧认定脱离则锁存并抑制。当期不会继续提交探测意图。Cancel不清锁存，Reset才清；生产恢复入口尚未接通。"]],
            formulas=[["探测前馈", "I ← clamp(I−0.0002(vtarget,old−vfiltered), −0.5, 0.5)；Tff=−0.5+I", "I与Tff单位N·m；速度单位rad/s。"], ["MIT例外", "MIT(Tff, 0, vtarget, 0, 4)", "这里只限制前馈，KD产生的总闭环力矩还须电机端限流/限矩。"]],
            states=rows(("WAIT_STILL", ">0.5 s静止条件", "下一周期开始主动覆盖"), ("FIRST", "目标0.3 rad/s", "窗口满足>0.3 s转SETTLE"), ("SETTLE", "目标0.5 rad/s", "等待>0.3 s转CONFIRM"), ("CONFIRM", "目标0.5 rad/s", "窗口满足>0.3 s锁存；失配回FIRST"), ("DETACHED", "锁存并停止", "Cancel保留，需明确Reset；当前无完整业务恢复接口")),
            parameters=rows(("WEAR_BIAS_NM", "−0.5 N·m", "有效", "积分修正基准"), ("WEAR_KD", "4", "有效", "电机端速度闭环项"), ("I", "±0.5 N·m", "有效", "积分修正；固定10 ms模型"), ("探测总超时", "未定义", "待确认", "不能无限持续主动探测")),
            issues=["N-04", "N-07", "N-08", "N-12"], questions=["允许探测的机械条件和总时限？", "正反向绝对速度相同会否造成误判？", "误报、漏报、延迟的目标及标签数据在哪里？"], requirements=["C-WEAR-01", "C-WEAR-04", "C-WEAR-05", "P-WEAR-01", "P-WEAR-03"],
            sources=["Application/Src/Control/wear_detection.c", "Application/Src/Control/mode_actuator.c", "Task/Src/mode_control_task.c"], lab="wear")
    ]


def snapshot_sources(legacy_root):
    paths = [(p.relative_to(ROOT).as_posix(), p) for p in sorted((ROOT / 'Application/Src/Control').glob('*.c'))]
    paths += [(n, ROOT / n) for n in ('Application/Src/canfd_app.c', 'Application/Src/mainboard_registers.c', 'Task/Src/mode_control_task.c')]
    for n in ('Core/APP/task_motor.c', 'Core/APP/task_mcu.c', 'Core/protocol/TX_usart_motor.c'):
        if (legacy_root / n).exists():
            paths.append(('X1/' + n, legacy_root / n))
    sources, functions = [], []
    pattern = re.compile(r'^(?P<private>static\s+)?(?:void|bool|float|int32_t|uint8_t|weak_trigger_t|HAL_StatusTypeDef)\s+(?P<name>\w+)\([^;{}]*\)\s*\{', re.M)
    for key, path in paths:
        text = read_text(path).replace('\r\n', '\n')
        masked = re.sub(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"', lambda m: re.sub(r'[^\n]', ' ', m.group(0)), text, flags=re.S)
        sources.append(dict(path=key, name=path.name, text=text, sha256=hashlib.sha256(path.read_bytes()).hexdigest(), lines=len(text.splitlines())))
        for m in pattern.finditer(masked):
            cursor, depth = m.end(), 1
            while cursor < len(masked) and depth:
                depth += (masked[cursor] == '{') - (masked[cursor] == '}')
                cursor += 1
            prefix = text[:m.start()].rstrip()
            doc = ''
            doc_start = m.start()
            if prefix.endswith('*/'):
                begin = prefix.rfind('/**')
                if begin >= 0 and '/*' not in prefix[begin + 3:]:
                    doc = prefix[begin:]
                    doc_start = begin
            brief = re.search(r'@brief\s+([^\n]+)', doc)
            functions.append(dict(name=m['name'], private=bool(m['private']), path=key,
                line=text[:m.start()].count('\n')+1, endLine=text[:cursor].count('\n')+1,
                docLine=text[:doc_start].count('\n')+1, brief=brief[1].strip() if brief else m['name'],
                documentation=re.sub(r'^\s*\* ?', '', doc, flags=re.M).strip('/\n ')))
    return sources, functions


def build(legacy_root):
    modes = [gait_mode(False), gait_mode(True), pulse_mode(True), weak_mode(True), weak_mode(False), pulse_mode(False)] + extra_modes()
    modes.sort(key=lambda m: 100 if m['code'] is None else m['code'])
    documents = []
    filenames = ['逆向重建需求说明书.md', '当前代码合理性与优化评估.md', '模式功能说明书.md', '模式与穿戴控制接入.md']
    for index, filename in enumerate(filenames):
        text = read_text(ROOT / 'Docs' / filename)
        pieces = re.split(r'(?=^## )', text, flags=re.M)
        sections = []
        for number, part in enumerate(pieces):
            title = next((line.lstrip('# ').strip() for line in part.splitlines() if line.startswith('#')), filename)
            sections.append(dict(id=f'doc-{index}-{number}', title=title, markdown=part))
        documents.append(dict(id=str(index), title=filename[:-3], filename=filename, text=text, sections=sections))
    issues = []
    for line in documents[1]['text'].splitlines():
        cells = [c.strip() for c in line.strip('|').split('|')]
        if line.startswith('|') and len(cells) >= 3 and re.match(r'[NO]-\d{2}', cells[0]):
            issues.append(dict(id=cells[0].split(' / ')[0], priority=cells[0].split(' / ')[1] if ' / ' in cells[0] else '旧版',
                               title=cells[1], evidence=cells[2] if len(cells)>2 else '', recommendation=cells[3] if len(cells)>3 else ''))
    fields = []
    header = read_text(ROOT / 'Application/Inc/Control/mode_legacy_internal.h')
    for m in re.finditer(r'\b(float|uint32_t|uint8_t|bool)\s+(\w+)(\[[^\]]+\])?;\s*/\*(.*?)\*/', header, re.S):
        description = re.sub(r'\s+', ' ', m[4]).strip()
        category = re.search(r'\[(.*?)\]', description)
        fields.append(dict(name=m[2], type=m[1]+(m[3] or ''), description=description, category=category[1] if category else '其他'))
    sources, functions = snapshot_sources(legacy_root)
    evidence = json.loads(read_text(ROOT / 'Docs/control_review_evidence.json'))
    data = dict(date='2026-11-10', title='模式控制知识库', modes=modes, documents=documents, fields=fields,
                issues=issues, sources=sources, functions=functions, evidence=evidence)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'data.js').write_text('window.MODE_KNOWLEDGE = '+json.dumps(data, ensure_ascii=False, separators=(',', ':'))+';\n', encoding='utf-8')
    html = (OUT / 'index.html').read_text(encoding='utf-8')
    html = html.replace('<link rel="stylesheet" href="explorer.css">', '<style>'+ (OUT / 'explorer.css').read_text(encoding='utf-8')+'</style>')
    for asset in ['data.js', 'explorer.js']:
        script = (OUT / asset).read_text(encoding='utf-8').replace('</script', '<\\/script')
        script = script.replace('../control_review_evidence.json', 'control_review_evidence.json')
        html = html.replace(f'<script src="{asset}" defer></script>', '<script defer>'+script+'</script>')
    # Inline scripts execute while parsing, so keep their original order after the body.
    scripts = re.findall(r'<script defer>.*?</script>', html, flags=re.S)
    html = re.sub(r'<script defer>.*?</script>\s*', '', html, flags=re.S)
    html = html.replace('</body>', '\n'.join(scripts)+'\n</body>')
    html = html.replace('../逆向重建需求说明书.md', '逆向重建需求说明书.md')
    (ROOT / 'Docs' / '模式控制知识库.html').write_text(html, encoding='utf-8')
    assert len(modes)==11 and len(fields)==132
    print(f'Built offline knowledge: {len(modes)-1} modes + wear; {len(fields)} fields; {len(functions)} functions; {len(issues)} findings.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--legacy-root', type=Path, default=ROOT.parents[2] / 'X1_oldFramework')
    build(parser.parse_args().legacy_root)
