"""CAN FD backends. ZQWL configuration follows the existing S2 motor tool."""
import time
from collections import deque

import can
import serial

from zqwl_codec import AdapterParser, CanFrame, config_command, encode_frame


class ZqwlBus:
    def __init__(self, port, channel=0, baudrate=115200, cancel=None, serial_factory=serial.Serial):
        if channel not in range(4):
            raise ValueError("CAN 通道号须在 0～3 范围内")
        self.channel = channel
        self.parser = AdapterParser()
        self.frames = deque(maxlen=256)
        self.last_heartbeat = time.monotonic()
        self.port = serial_factory(port=None, baudrate=baudrate, timeout=0, write_timeout=0.2,
                                   rtscts=False, dsrdtr=False)
        try:
            self.port.dtr = False
            self.port.rts = False
            self.port.port = port
            self.port.open()
            time.sleep(0.1)
            settings = bytes((channel,)) + bytes(15)  # nominal=1M, data=5M, normal mode
            switches = bytearray(16)
            switches[0] = 1
            switches[2 + channel] = 1
            for command in (config_command(0x44), config_command(0x42, settings),
                            config_command(0x42, bytes((channel,)), write=False),
                            config_command(0x44, switches)):
                if cancel is not None and cancel.is_set():
                    raise OSError("已取消连接")
                self._write(command)
                time.sleep(0.05)
            written = verified = started = enabled = False
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                if cancel is not None and cancel.is_set():
                    raise OSError("已取消连接")
                for kind, packet in self._events():
                    if kind == "config":
                        matching = packet[4:7] == settings[:3] and packet[17] == 0
                        if packet[2:4] == b"BW" and matching:
                            written = True
                        elif written and packet[2:4] == b"BR" and matching:
                            verified = True
                        elif verified and packet[2:4] == b"DW" and packet[4:20] == switches:
                            started = True
                    elif kind == "heartbeat" and started:
                        state = self._heartbeat(packet)
                        enabled = bool(state & (1 << (5 if channel % 2 == 0 else 4)))
                    elif kind == "frame":
                        self._frame(packet)
                if written and verified and started and enabled:
                    break
                time.sleep(0.005)
            else:
                state = lambda ok: "成功" if ok else "未完成"
                raise OSError(f"ZQWL 配置超时：参数写入{state(written)}，参数读回{state(verified)}，通道开启{state(started)}，开启心跳{state(enabled)}")
        except Exception:
            self.shutdown()
            raise

    def _write(self, packet):
        if self.port.write(packet) != len(packet):
            raise OSError("USB 串口数据未完整写入")

    def _events(self):
        return self.parser.feed(self.port.read(min(self.port.in_waiting, 4096)))

    def _heartbeat(self, packet):
        if packet[1] == 0xFF and self.channel >= 2:
            raise OSError("此适配器仅支持 CAN0 和 CAN1 通道")
        state = packet[10 if packet[1] == 0xFF else 18 + self.channel // 2]
        self.last_heartbeat = time.monotonic()
        error = (state >> (2 if self.channel % 2 == 0 else 0)) & 3
        if error:
            reason = {1: "错误警告", 2: "被动错误", 3: "总线离线"}[error]
            raise OSError(f"CAN{self.channel} 总线异常：{reason}，请检查接线、终端电阻和通信速率")
        return state

    def _frame(self, frame):
        if frame.channel == self.channel and frame.can_id == 0x681:
            self.frames.append(can.Message(arbitration_id=frame.can_id, data=frame.data,
                                           is_extended_id=frame.extended, is_remote_frame=frame.remote,
                                           is_fd=frame.fd, bitrate_switch=frame.brs))

    def send(self, message, timeout=0):
        self._write(encode_frame(CanFrame(self.channel, message.arbitration_id, bytes(message.data),
                                         message.is_fd, message.bitrate_switch, message.is_extended_id,
                                         message.is_remote_frame)))

    def recv(self, timeout=0):
        for kind, packet in self._events():
            if kind == "heartbeat":
                self._heartbeat(packet)
            elif kind == "frame":
                self._frame(packet)
        if time.monotonic() - self.last_heartbeat > 3:
            raise OSError("ZQWL 适配器心跳超时，请检查 USB 是否断开")
        return self.frames.popleft() if self.frames else None

    def shutdown(self):
        if self.port.is_open:
            try:
                self._write(config_command(0x44))
            except (OSError, serial.SerialException):
                pass
            finally:
                self.port.close()


def open_bus(interface, port, channel=0, baudrate=115200, cancel=None):
    if interface == "zqwl":
        return ZqwlBus(port, channel, baudrate, cancel)
    if interface == "pcan":
        # PCAN FD requires a complete clock/segment timing configuration.
        timing = can.BitTimingFd(f_clock=80_000_000, nom_brp=1, nom_tseg1=63, nom_tseg2=16,
                                nom_sjw=16, data_brp=1, data_tseg1=11, data_tseg2=4, data_sjw=4)
        return can.Bus(interface="pcan", channel=port, timing=timing, fd=True,
                       can_filters=[{"can_id": 0x681, "can_mask": 0x7FF, "extended": False}])
    return can.Bus(interface=interface, channel=port, fd=True, bitrate=1_000_000,
                   data_bitrate=5_000_000,
                   can_filters=[{"can_id": 0x681, "can_mask": 0x7FF, "extended": False}])
