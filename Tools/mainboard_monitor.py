"""S2 mainboard CAN FD register monitor. Install python-can; run this file."""
import queue
import threading
import struct
import time
import tkinter as tk
from tkinter import ttk, messagebox
from tkinter import font as tkfont

REGISTERS = {
    0: ("协议版本", False), 1: ("运行时间（ms）", False),
    2: ("系统模式（业务层提供）", False), 3: ("挡位（业务层提供）", False),
    4: ("控制权：0 本地 / 1 等待接管 / 2 大脑 / 3 锁定", False),
    5: ("电机在线状态：位0 左电机 / 位1 右电机", False),
    6: ("大脑控制租约有效", False), 7: ("业务数据有效位：位0 模式 / 位1 挡位", False), 8: ("CAN 接收帧数", False),
    9: ("CAN 发送提交帧数", False), 10: ("CAN 错误状态", False),
    11: ("IMU 数据有效（0 无效 / 1 有效）", False), 12: ("IMU 采样时间（ms）", False),
    13: ("X 轴加速度（mg）", False), 14: ("Y 轴加速度（mg）", False),
    15: ("Z 轴加速度（mg）", False), 16: ("X 轴角速度（0.001°/s）", False),
    17: ("Y 轴角速度（0.001°/s）", False), 18: ("Z 轴角速度（0.001°/s）", False),
    19: ("横滚角（0.001°）", False), 20: ("俯仰角（0.001°）", False), 21: ("航向角（0.001°）", False),
    22: ("左电机最近故障位图", False), 23: ("右电机最近故障位图", False),
    24: ("心跳超时后的电机禁用回退（1 已启动）", False),
    25: ("大脑心跳超时次数", False),
    26: ("回退兼容字段（禁用策略固定为 0）", False),
    27: ("本地算法实际使能（0 关闭 / 1 开启）", False),
    28: ("左电机流程（1等在线/2等禁用ACK/4已禁用/5失败）", False),
    29: ("右电机流程（1等在线/2等禁用ACK/4已禁用/5失败）", False),
    30: ("左电机回退错误码", False), 31: ("右电机回退错误码", False),
    32: ("本地算法使能（0 关闭 / 1 开启）", True), 33: ("允许大脑接管（0 禁止 / 1 允许）", True),
    34: ("大脑心跳超时（100～5000 ms）", True), 35: ("解除停止锁定（写入 1）", True),
    36: ("左电机反馈状态（2未使能/3待机/4力矩/8故障）", False),
    37: ("右电机反馈状态（255无反馈）", False),
    38: ("左电机最近事务应答结果（0成功）", False),
    39: ("右电机最近事务应答结果（0成功）", False),
    40: ("融合姿态有效（0 无效 / 1 有效）", False),
    41: ("X1 姿态类别", False),
    42: ("AI 识别建议（0 强力 / 1 柔和）", False),
    43: ("融合姿态采样时间（ms）", False),
    44: ("双侧关节零位有效（0 否 / 1 是）", False),
}
SIGNED = set(range(13, 22))


def request(address, value=None):
    return struct.pack("<BBHI", 1 if value is None else 2, 0, address, 0 if value is None else value)


class Monitor:
    def __init__(self, root):
        self.root = root
        self.bus = None
        self.pending = None
        self.verified = False
        self.last_reply = 0.0
        self.readback = None
        self.queued_write = None
        self.addresses = iter(REGISTERS)
        self.status = tk.StringVar(value="未连接，数据不可用")
        root.title("S2 主控板寄存器上位机")
        root.geometry("1100x780")
        root.minsize(1000, 620)
        for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont"):
            tkfont.nametofont(name).configure(family="Microsoft YaHei UI", size=10)
        ttk.Style(root).configure("Treeview", rowheight=28)
        bar = ttk.Frame(root, padding=8)
        bar.pack(fill="x")
        self.open_results = queue.Queue()
        self.connect_cancel = threading.Event()
        self.connect_generation = 0
        self.opening = False
        self.interface = tk.StringVar(value="zqwl")
        self.channel = tk.StringVar(value="")
        self.can_channel = tk.StringVar(value="0")
        self.baudrate = tk.StringVar(value="115200")
        ttk.Label(bar, text="适配器类型").pack(side="left")
        ttk.Combobox(bar, textvariable=self.interface, values=("zqwl", "pcan", "socketcan", "virtual"), width=10).pack(side="left")
        ttk.Label(bar, text="串口／通道").pack(side="left")
        ttk.Entry(bar, textvariable=self.channel, width=20).pack(side="left")
        ttk.Button(bar, text="扫描串口", command=self.scan_ports).pack(side="left")
        ttk.Label(bar, text="CAN 通道").pack(side="left")
        ttk.Combobox(bar, textvariable=self.can_channel, values=("0", "1", "2", "3"), width=2).pack(side="left")
        ttk.Label(bar, text="USB 波特率").pack(side="left")
        ttk.Entry(bar, textvariable=self.baudrate, width=8).pack(side="left")
        ttk.Button(bar, text="连接（1M / 5M FD）", command=self.connect).pack(side="left")
        ttk.Button(bar, text="断开连接", command=self.disconnect).pack(side="left")
        table = ttk.Frame(root)
        table.pack(fill="both", expand=True, padx=8)
        self.tree = ttk.Treeview(table, columns=("address", "name", "access", "value", "age"), show="headings")
        for col, width in (("address", 70), ("name", 440), ("access", 60), ("value", 130), ("age", 140)):
            self.tree.heading(col, text={"address": "地址", "name": "寄存器名称", "access": "权限", "value": "当前值", "age": "距上次更新"}[col])
            self.tree.column(col, width=width)
        for address, (name, writable) in REGISTERS.items():
            self.tree.insert("", "end", iid=str(address), values=(f"0x{address:04X}", name, "读写" if writable else "只读", "暂无数据", ""))
        scroll = ttk.Scrollbar(table, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.tree.pack(side="left", fill="both", expand=True)
        controls = ttk.Frame(root, padding=8)
        controls.pack(fill="x")
        self.value = tk.StringVar(value="0")
        ttk.Label(controls, text="选中寄存器的写入值（十进制或 0x 十六进制）").pack(side="left")
        ttk.Entry(controls, textvariable=self.value, width=16).pack(side="left")
        ttk.Button(controls, text="写入选中寄存器", command=self.write).pack(side="left")
        ttk.Label(root, text="IMU 数据须结合有效标志和采样时间判断。配置仅在本次运行中有效，重启恢复默认值。").pack()
        ttk.Label(root, textvariable=self.status).pack(fill="x", padx=8, pady=8)
        self.samples = {}
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.scan_ports()
        root.after(20, self.poll)

    def scan_ports(self):
        try:
            from serial.tools import list_ports
            ports = list(list_ports.comports())
            self.status.set("可用串口：" + (", ".join(f"{p.device} ({p.description})" for p in ports) or "未检测到串口"))
            physical = [p for p in ports if p.vid is not None]
            if not self.channel.get() and physical:
                self.channel.set(physical[0].device)
        except ImportError:
            self.status.set("缺少串口通信依赖，请使用 start_mainboard_monitor.bat 安装依赖后启动")

    def connect(self):
        if self.opening:
            self.status.set("正在配置适配器，点击“断开连接”可取消")
            return
        self.disconnect()
        interface, port = self.interface.get().strip(), self.channel.get().strip()
        if not port:
            messagebox.showerror("连接失败", "请选择适配器串口（ZQWL），或填写通道名称（如 PCAN_USBBUS1）。")
            return
        try:
            channel, baudrate = int(self.can_channel.get()), int(self.baudrate.get())
        except ValueError:
            messagebox.showerror("连接失败", "CAN 通道号和 USB 波特率必须为整数")
            return
        cancel = self.connect_cancel = threading.Event()
        generation = self.connect_generation
        self.opening = True
        self.status.set("正在配置适配器，等待参数读回和适配器心跳……")

        def worker():
            bus = None
            try:
                from mainboard_transport import open_bus
                bus = open_bus(interface, port, channel, baudrate, cancel)
                if cancel.is_set():
                    bus.shutdown()
                    return
                self.open_results.put((generation, bus, None))
            except Exception as error:
                self.open_results.put((generation, None, str(error)))
        threading.Thread(target=worker, daemon=True).start()

    def disconnect(self):
        self.connect_generation += 1
        self.connect_cancel.set()
        self.opening = False
        if self.bus is not None:
            try:
                self.bus.shutdown()
            except Exception as error:
                self.status.set(f"关闭适配器失败：{error}")
        self.bus = None
        self.pending = None
        self.queued_write = None
        self.readback = None
        self.verified = False
        self.last_reply = 0.0
        self.addresses = iter(REGISTERS)
        self.samples.clear()
        for address in REGISTERS:
            self.tree.set(str(address), "value", "暂无数据")
            self.tree.set(str(address), "age", "")
        self.status.set("未连接")

    def send(self, address, value=None):
        import can
        self.bus.send(can.Message(arbitration_id=0x601, is_extended_id=False,
                                  is_fd=True, bitrate_switch=True, data=request(address, value)), timeout=0)
        self.pending = (address, 0x81 if value is None else 0x82, time.monotonic())

    def write(self):
        selected = self.tree.selection()
        if not selected or self.bus is None or not self.verified:
            return
        address = int(selected[0])
        if not REGISTERS[address][1]:
            messagebox.showerror("只读寄存器", "此状态寄存器为只读，不支持写入。")
            return
        if self.queued_write is not None or self.readback is not None:
            self.status.set("上一项配置仍在写入或校验，请稍候")
            return
        try:
            try:
                value = int(self.value.get(), 0)
            except ValueError:
                raise ValueError("请输入有效整数，十六进制请以 0x 开头") from None
            if address in (32, 33) and value not in (0, 1):
                raise ValueError("使能值只能为 0（关闭）或 1（开启）")
            if address == 34 and not 100 <= value <= 5000:
                raise ValueError("超时时间须在 100～5000 ms 范围内")
            if address == 35 and value != 1:
                raise ValueError("解除锁定命令须写入 1")
            if not 0 <= value <= 0xFFFFFFFF:
                raise ValueError("写入值须在 0～4294967295 范围内")
            self.queued_write = (address, value)
        except Exception as error:
            messagebox.showerror("写入失败", str(error))

    def poll(self):
        now = time.monotonic()
        try:
            while not self.open_results.empty():
                generation, bus, error = self.open_results.get_nowait()
                if generation != self.connect_generation:
                    if bus is not None:
                        bus.shutdown()
                    continue
                self.opening = False
                if error:
                    self.status.set("适配器连接失败：" + error)
                    messagebox.showerror("适配器连接失败", error)
                else:
                    self.bus = bus
                    self.status.set("适配器已就绪，正在等待主控应答（主控尚未连接）")
            if self.bus is not None:
                for _ in range(32):
                    msg = self.bus.recv(timeout=0)
                    if msg is None:
                        break
                    if msg.is_error_frame or msg.is_remote_frame or msg.is_extended_id or not msg.is_fd or msg.arbitration_id != 0x681 or len(msg.data) != 8:
                        continue
                    op, result, address, value = struct.unpack("<BBHI", msg.data)
                    if self.pending is None or (address, op) != self.pending[:2]:
                        continue
                    self.pending = None
                    if result:
                        self.readback = None
                        self.status.set(f"寄存器 0x{address:04X} 操作被拒绝，状态码：{result}")
                    else:
                        self.last_reply = now
                        if address == 0 and op == 0x81 and not self.verified:
                            if value != 1:
                                raise ValueError(f"不支持的主控协议版本：{value}")
                            self.verified = True
                            self.status.set("主控通信已验证，连接正常")
                        if self.readback is not None and op == 0x81 and address == self.readback[0]:
                            expected = self.readback[1]
                            self.readback = None
                            self.status.set(f"配置读回校验成功：0x{address:04X} = {value}" if value == expected
                                            else f"配置读回不一致：0x{address:04X}，期望 {expected}，实际 {value}")
                        if address in SIGNED and value >= 0x80000000:
                            value -= 0x100000000
                        self.tree.set(str(address), "value", str(value))
                        self.samples[address] = now
                        if op == 0x82:
                            if address == 35:
                                self.status.set("解除锁定命令已接受，正在查询控制权状态")
                                self.readback = (4, 0)
                            else:
                                self.status.set(f"寄存器 0x{address:04X} 写入已应答，等待读回校验")
                if self.pending is not None and now - self.pending[2] > 0.3:
                    self.status.set(f"主控应答超时：寄存器 0x{self.pending[0]:04X}，数据可能已过期")
                    if self.pending[1] == 0x82 or self.readback is not None:
                        self.status.set("配置结果未知（应答超时），请先查询确认，再决定是否重试")
                    self.pending = None
                    self.verified = False
                    self.readback = None
                    self.queued_write = None
                if self.pending is None and not self.verified:
                    self.send(0)
                if self.pending is None and self.readback is not None:
                    self.send(self.readback[0])
                if self.pending is None and self.queued_write is not None:
                    self.send(*self.queued_write)
                    self.readback = self.queued_write
                    self.queued_write = None
                if self.pending is None:
                    address = next(self.addresses, None)
                    if address is None:
                        self.addresses = iter(REGISTERS)
                        address = next(self.addresses)
                    self.send(address)
            for address, stamp in self.samples.items():
                age = now - stamp
                self.tree.set(str(address), "age", f"{age:.1f} 秒" + ("（已过期）" if age > 2 else ""))
        except Exception as error:
            self.status.set(str(error))
            self.disconnect()
            self.status.set("通信失败：" + str(error))
        self.root.after(20, self.poll)

    def close(self):
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    import sys
    if "--verify-link" in sys.argv:
        import argparse
        from mainboard_diagnostics import verify_link
        parser = argparse.ArgumentParser()
        parser.add_argument("--verify-link", metavar="COM_PORT", required=True)
        parser.add_argument("--report", required=True)
        options = parser.parse_args()
        raise SystemExit(verify_link(options.verify_link, options.report))
    else:
        window = tk.Tk()
        Monitor(window)
        window.mainloop()
