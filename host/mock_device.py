"""
mock_device.py — 用纯 Python 模拟一块跑着 ESP32BoatControl 固件的板子。

作用：没有硬件时，让上位机（boatlink / GUI / CLI / selftest）可以完整跑通协议：
    * 收到任意一行数据 -> 进入调参模式并发 `$READY`
    * 心跳 `hb` -> 回 `$HB` 实时状态（15 字段，协议不变）
    * `dump / get / set / mode / bench / thr / rud / stop / cal / zero / bye`
    * 心跳超时（1s）自动退出调参模式，发 `$BYE`
    * 参数按固件同样的范围限幅
    * **ESP32 新增**：`$TLM` 扩展遥测帧（按 telemhz 主动推送）、`$NET` 帧、
      `net / wifi / ble / telem / udpb / tlm` 命令

两种用法
--------
1. 进程内当"串口"用（GUI --mock / selftest 走的就是这条）::

       from mock_device import MockSerial
       link = BoatLink()
       link.connect(transport=MockSerial())

2. 起一个本地 TCP 服务器，专门验证 boatlink.connect_tcp（无硬件也能测 WiFi 链路）::

       python mock_device.py --tcp 5765
       # 另一个终端: python cli.py --tcp 127.0.0.1:5765 --monitor

   这条路径用标准库 socketserver + threading，被 import 时不会启动任何线程/端口。

被 import 时除了类定义不会有副作用：所有线程都在实例构造时才启动。
"""

from __future__ import annotations

import argparse
import math
import socket
import socketserver
import sys
import threading
import time
from typing import Dict, List, Tuple

PROTOCOL_VERSION = 1
#: $TLM 扩展遥测帧自己的协议版本（与 $HB 的 proto 字段相互独立）
TELEM_PROTOCOL_VERSION = 2
FIRMWARE_VERSION = "0.3.0"
HOST_TIMEOUT = 1.0

#: 与 ESP32 固件参数表保持一致：(默认值, 下限, 上限, 是否整型)
#: 最后一项 telemhz 是 ESP32 新增的：主动遥测推送频率（0=关闭）
PARAMS: Dict[str, Tuple[float, float, float, bool]] = {
    "mode": (0, 0, 1, True),
    "kp": (2.5, 0, 50, False),
    "ki": (0.8, 0, 50, False),
    "kd": (0.0, 0, 50, False),
    "akp": (2.0, 0, 50, False),
    "aki": (0.1, 0, 50, False),
    "akd": (0.0, 0, 50, False),
    "maxrate": (180, 10, 720, False),
    "ff": (0.8, 0, 1.5, False),
    "trim": (0.0, -300, 300, False),
    "rcmin": (1000, 800, 1500, True),
    "rcmax": (2000, 1500, 2200, True),
    "rcmid": (1500, 1200, 1800, True),
    "rchalf": (500, 100, 700, True),
    "deadband": (15, 0, 100, True),
    "idle": (1000, 900, 1500, True),
    "thrmax": (2000, 1200, 2100, True),
    "rudmid": (1500, 1000, 2000, True),
    "rudhalf": (500, 100, 500, True),
    "fsms": (120, 20, 1000, True),
    "armus": (1050, 1000, 1500, True),
    "armms": (500, 0, 5000, True),
    "autosave": (1, 0, 1, True),
    "rudinv": (0, 0, 1, True),
    "kimin": (-500.0, -2000, 0, False),
    "kimax": (500.0, 0, 2000, False),
    "klpf": (20.0, 0, 200, False),
    "akimin": (-180.0, -720, 0, False),
    "akimax": (180.0, 0, 720, False),
    "aklpf": (10.0, 0, 200, False),
    "imulpf": (30.0, 0, 200, False),
    "imudz": (0.05, 0, 5, False),
    "telemhz": (20, 0, 50, True),
}


def _fmt(value: float, is_int: bool) -> str:
    if is_int:
        return str(int(round(value)))
    text = f"{value:.3f}".rstrip("0").rstrip(".")
    return text or "0"


class MockFlash:
    """模拟板载参数页：保存/上电载入的语义与固件一致。"""

    def __init__(self) -> None:
        self.image: Dict[str, float] | None = None
        self.saves = 0


class MockSerial:
    """模拟串口对象：接口对 pyserial.Serial 的最小子集。

    同时它也是"设备逻辑"的宿主：`_handle()` 就是固件的命令解释器。
    TCP 服务器模式复用同一个类（见 `_TcpDevice`），保证两种用法协议完全一致。
    """

    def __init__(self, verbose: bool = False, flash: MockFlash | None = None) -> None:
        self.verbose = verbose
        self.flash = flash if flash is not None else MockFlash()
        self.is_open = True
        self.timeout = 0.02
        self._lock = threading.Lock()
        self._rx: List[bytes] = []  # 设备要发给上位机的数据
        self._params = {name: spec[0] for name, spec in PARAMS.items()}
        self._loaded_from_flash = False
        # 模拟上电：Flash 里有有效参数就载入
        if self.flash.image is not None:
            for name, value in self.flash.image.items():
                if name in PARAMS:
                    self._params[name] = float(value)
            self._loaded_from_flash = True
        self._tuning = False
        self._last_rx = 0.0
        self._created = time.monotonic()
        # 模拟的实时状态
        self.state = 1  # WAIT_ARM
        self.armed = 0
        self.imu_ok = 1
        self.rc_ok = 1
        self.rc_thr = 1000
        self.rc_rud = 1500
        self.out_thr = 1000
        self.out_rud = 1500
        self.yaw_rate_dps = 0.0
        self.yaw_deg = 0.0
        self.pid_us = 0
        self._bench = False
        # ---- ESP32 扩展遥测的模拟状态 ----
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.rate_setpoint_dps = 0.0
        self.wifi_mode = "ap"           # off / ap / sta
        self.ip = "192.168.4.1"         # AP 模式默认网关地址
        self.tcp_port = 5765
        self.tcp_clients = 0
        self.rssi = -58                 # 无 WiFi（off）时为 0
        self.ble_on = 1
        self.ble_conn = 0
        self.heap_kb = 142              # 合理假值：ESP32 空闲堆约 100~200KB
        self.loop_us = 4000             # 250Hz 控制环
        self.wifi_ssid = "ESP32BoatControl"
        self.wifi_pass = "12345678"
        self.udp_broadcast = 0
        self._telem_last_hz = 20        # `telem on` 恢复用的"上次频率"
        self._last_telem = 0.0

        self._watch = threading.Thread(target=self._timeout_watch, name="mock-timeout", daemon=True)
        self._watch.start()
        # 主动遥测推送线程：只有进入调参模式后才真正发帧
        self._telem_thread = threading.Thread(target=self._telem_loop, name="mock-telem", daemon=True)
        self._telem_thread.start()

    # ---------------------------------------------------------- pyserial 接口
    def write(self, data: bytes) -> int:
        for raw in data.split(b"\n"):
            line = raw.decode("ascii", errors="ignore").strip()
            if line:
                self.feed(line)
        return len(data)

    def readline(self) -> bytes:
        deadline = time.monotonic() + self.timeout
        while True:
            with self._lock:
                if self._rx:
                    return self._rx.pop(0)
            if time.monotonic() >= deadline or not self.is_open:
                return b""
            time.sleep(0.002)

    def in_waiting(self) -> int:
        with self._lock:
            return sum(len(line) for line in self._rx)

    def reset_input_buffer(self) -> None:
        with self._lock:
            self._rx.clear()

    def close(self) -> None:
        self.is_open = False

    # ------------------------------------------------------------ 设备侧逻辑
    def emit(self, line: str) -> None:
        if self.verbose:
            print(f"[mock->host] {line}")
        with self._lock:
            self._rx.append((line + "\r\n").encode("ascii", errors="replace"))

    def feed(self, line: str) -> None:
        """喂一行命令给"设备"（TCP 服务器模式直接调用它，绕过 write()）。"""
        self._handle(line)

    def _timeout_watch(self) -> None:
        while self.is_open:
            time.sleep(0.05)
            if self._tuning and (time.monotonic() - self._last_rx) > HOST_TIMEOUT:
                self._tuning = False
                self.emit("$BYE,heartbeat timeout")

    def _telem_loop(self) -> None:
        """按 telemhz 主动推送 `$TLM`（进入调参模式后才推，退出就停）。

        用 20ms 的轮询粒度，既能覆盖 50Hz 上限，又不会空转烧 CPU。
        """
        while self.is_open:
            time.sleep(0.02)
            if not self._tuning:
                continue
            hz = float(self._params.get("telemhz", 0) or 0)
            if hz <= 0:
                continue
            interval = 1.0 / hz
            now = time.monotonic()
            if now - self._last_telem < interval:
                continue
            self._last_telem = now
            # 让姿态有点变化，曲线看起来才像真的（纯演示用）
            age = now - self._created
            self.roll_deg = 3.0 * math.sin(age * 0.8)
            self.pitch_deg = 1.8 * math.sin(age * 0.45)
            half = float(self._params.get("rudhalf", 500) or 500)
            maxrate = float(self._params.get("maxrate", 180) or 180)
            self.rate_setpoint_dps = (self.out_rud - float(self._params.get("rudmid", 1500))) / half * maxrate
            self.emit(self._tlm_line())

    def _tlm_line(self) -> str:
        """拼一帧 `$TLM`（字段顺序与固件一致；数值都是"物理量 × 10"的整数）。"""
        return (
            "$TLM,proto={proto},up={up},st={st},arm={arm},imu={imu},rc={rc},"
            "thr={thr},rud={rud},othr={othr},orud={orud},gz={gz},yaw={yaw},pid={pid},"
            "roll={roll},pit={pit},sp={sp},mode={mode},rssi={rssi},tcp={tcp},"
            "ble={ble},heap={heap},loop={loop},fw={fw}".format(
                proto=TELEM_PROTOCOL_VERSION,
                up=int(time.monotonic() - self._created),
                st=self.state,
                arm=self.armed,
                imu=self.imu_ok,
                rc=self.rc_ok,
                thr=self.rc_thr,
                rud=self.rc_rud,
                othr=self.out_thr,
                orud=self.out_rud,
                gz=int(round(self.yaw_rate_dps * 10)),
                yaw=int(round(self.yaw_deg * 10)),
                pid=self.pid_us,
                roll=int(round(self.roll_deg * 10)),
                pit=int(round(self.pitch_deg * 10)),
                sp=int(round(self.rate_setpoint_dps * 10)),
                mode=int(self._params.get("mode", 0)),
                rssi=int(self.rssi) if self.wifi_mode != "off" else 0,
                tcp=self.tcp_clients,
                # 与固件一致：$TLM 的 ble 字段是"BLE 是否已有连接"，$NET 才区分开关/连接
                ble=int(self.ble_conn),
                heap=self.heap_kb,
                loop=self.loop_us,
                fw=FIRMWARE_VERSION,
            )
        )

    def _net_line(self) -> str:
        """$NET,mode,ip,port,clients,rssi,ble_on,ble_conn,ssid（ssid 放最后）。"""
        return "$NET,{mode},{ip},{port},{clients},{rssi},{ble},{conn},{ssid}".format(
            mode=self.wifi_mode,
            ip=self.ip,
            port=self.tcp_port,
            clients=self.tcp_clients,
            rssi=int(self.rssi) if self.wifi_mode != "off" else 0,
            ble=int(self.ble_on),
            conn=int(self.ble_conn),
            ssid=self.wifi_ssid,
        )

    def _enter_tuning(self) -> None:
        if self._tuning:
            return
        self._tuning = True
        self.emit(f"$READY,{PROTOCOL_VERSION},{FIRMWARE_VERSION},{len(self._params)}")
        self.emit("OK tuning mode on (send heartbeat 'hb' to keep it)")

    def _param_reply(self, name: str) -> str:
        spec = PARAMS[name]
        return f"{name}={_fmt(self._params[name], spec[3])}"

    def _apply_param(self, name: str, value: float) -> float:
        default, lo, hi, is_int = PARAMS[name]
        value = max(lo, min(hi, value))
        if is_int:
            value = float(int(round(value)))
        self._params[name] = value
        # 模拟固件的 autosave：开启时参数改动会落盘（真机是 2s 防抖，这里立即生效）
        if self._params.get("autosave", 0) and name != "autosave":
            self.flash.image = dict(self._params)
        return value

    # --------------------------------------------------------- 新增命令实现
    def _cmd_wifi(self, args: List[str]) -> None:
        if not args or args[0].lower() == "status":
            self.emit(
                "wifi mode={mode} ssid={ssid} ip={ip} port={port} clients={clients}".format(
                    mode=self.wifi_mode, ssid=self.wifi_ssid, ip=self.ip,
                    port=self.tcp_port, clients=self.tcp_clients,
                )
            )
            self.emit("OK wifi status")
            return
        first = args[0].lower()
        if first == "off":
            self.wifi_mode = "off"
            self.tcp_clients = 0
            self.rssi = 0
            self.emit("OK wifi off")
            return
        if first == "on":
            # 有保存的账号就回 STA，否则回到 AP 热点
            self.wifi_mode = "sta" if self.wifi_ssid else "ap"
            self.rssi = -60 if self.wifi_mode == "sta" else -58
            self.ip = "192.168.1.42" if self.wifi_mode == "sta" else "192.168.4.1"
            self.emit(f"OK wifi on ({self.wifi_mode})")
            return
        # wifi <ssid> <pass>：保存账号并重连
        if len(args) < 2:
            self.emit("ERR usage: wifi <ssid> <pass> | wifi on|off|status")
            return
        ssid, password = args[0], args[1]
        if " " in ssid or " " in password:
            self.emit("ERR ssid/pass must not contain spaces")
            return
        self.wifi_ssid = ssid
        self.wifi_pass = password
        self.wifi_mode = "sta"
        self.rssi = -61
        self.ip = "192.168.1.42"   # 假装 DHCP 拿到地址
        self.emit("OK wifi saved")
        return

    def _cmd_telem(self, args: List[str]) -> None:
        if not args:
            self.emit(f"telem hz={int(self._params.get('telemhz', 0))}")
            self.emit("OK telem")
            return
        word = args[0].lower()
        if word == "on":
            hz = self._telem_last_hz or 20
        elif word == "off":
            hz = 0
        else:
            try:
                hz = int(float(args[0]))
            except ValueError:
                self.emit("ERR usage: telem <0..50> | telem on|off")
                return
        hz = max(0, min(50, hz))
        if hz > 0:
            self._telem_last_hz = hz
        self._apply_param("telemhz", float(hz))
        self.emit(f"OK telem hz={hz}")
        return

    # ------------------------------------------------------------ 命令解释器
    def _handle(self, line: str) -> None:
        self._last_rx = time.monotonic()
        self._enter_tuning()

        tokens = [tok for tok in line.replace(",", " ").split() if tok]
        if not tokens:
            return
        cmd = tokens[0].lower()
        args = tokens[1:]

        if cmd == "hb":
            self.emit(
                "$HB,{proto},{tuning},{state},{armed},{imu},{rcok},{rct},{rcr},{outt},{outr},"
                "{gz},{yaw},{pid},{up}".format(
                    proto=PROTOCOL_VERSION,
                    tuning=int(self._tuning),
                    state=self.state,
                    armed=self.armed,
                    imu=self.imu_ok,
                    rcok=self.rc_ok,
                    rct=self.rc_thr,
                    rcr=self.rc_rud,
                    outt=self.out_thr,
                    outr=self.out_rud,
                    gz=int(round(self.yaw_rate_dps * 10)),
                    yaw=int(round(self.yaw_deg * 10)),
                    pid=self.pid_us,
                    up=int(time.monotonic() - self._created),
                )
            )
            return

        if cmd == "hello":
            self.emit(f"$READY,{PROTOCOL_VERSION},{FIRMWARE_VERSION},{len(self._params)}")
            self.emit("OK hello")
            return

        if cmd == "bye":
            self._tuning = False
            self.emit("$BYE,host bye")
            return

        if cmd == "help":
            self.emit("OK help (mock device: hb/hello/dump/get/set/mode/bench/thr/rud/stop/"
                      "cal/zero/defaults/save/load/flash/reset/bye/net/wifi/ble/telem/udpb/tlm)")
            return

        if cmd == "version":
            self.emit(f"mock device fw={FIRMWARE_VERSION} proto={PROTOCOL_VERSION} tlm={TELEM_PROTOCOL_VERSION}")
            self.emit(f"params={len(self._params)}")
            self.emit("OK version")
            return

        if cmd == "status":
            self.emit(f"state={self.state} armed={self.armed} tuning={int(self._tuning)}")
            self.emit(f"rc: thr={self.rc_thr}us rud={self.rc_rud}us")
            self.emit(f"out: thr={self.out_thr}us rud={self.out_rud}us")
            self.emit("OK status")
            return

        # ---- ESP32 新增命令：网络 / 蓝牙 / 遥测 ----
        if cmd == "net":
            self.emit(self._net_line())
            self.emit("OK net")
            return

        if cmd == "wifi":
            self._cmd_wifi(args)
            return

        if cmd == "ble":
            if not args:
                self.emit(f"ble on={int(self.ble_on)} conn={int(self.ble_conn)}")
                self.emit("OK ble")
                return
            word = args[0].lower()
            if word in ("on", "1", "true"):
                self.ble_on = 1
                # 模拟"已有一个 BLE 客户端连上"：固件的 $TLM ble 字段反映的是连接状态
                self.ble_conn = 1
                self.emit("OK ble on")
            elif word in ("off", "0", "false"):
                self.ble_on = 0
                self.ble_conn = 0
                self.emit("OK ble off")
            else:
                self.emit("ERR usage: ble on|off")
            return

        if cmd == "telem":
            self._cmd_telem(args)
            return

        if cmd == "udpb":
            if not args:
                self.emit(f"udpb on={self.udp_broadcast}")
                self.emit("OK udpb")
                return
            word = args[0].lower()
            if word in ("on", "1", "true"):
                self.udp_broadcast = 1
                self.emit("OK udpb on")
            elif word in ("off", "0", "false"):
                self.udp_broadcast = 0
                self.emit("OK udpb off")
            else:
                self.emit("ERR usage: udpb on|off")
            return

        if cmd == "tlm":
            self.emit(self._tlm_line())
            self.emit("OK tlm")
            return

        if cmd == "dump":
            for name in PARAMS:
                spec = PARAMS[name]
                self.emit(f"$P,{name},{_fmt(self._params[name], spec[3])}")
            self.emit(f"OK dump {len(PARAMS)}")
            return

        if cmd == "get":
            if not args or args[0].lower() not in PARAMS:
                self.emit("ERR usage: get <name>")
                return
            self.emit("OK " + self._param_reply(args[0].lower()))
            return

        if cmd == "set":
            if len(args) < 2 or args[0].lower() not in PARAMS:
                self.emit("ERR usage: set <name> <value>")
                return
            name = args[0].lower()
            try:
                value = self._apply_param(name, float(args[1]))
            except ValueError:
                self.emit("ERR bad value")
                return
            self.emit("OK " + self._param_reply(name))
            return

        if cmd == "mode":
            if not args:
                self.emit("ERR usage: mode single|cascade")
                return
            which = args[0].lower()
            if which in ("single", "0"):
                self._apply_param("mode", 0)
                self.emit("OK mode=single")
            elif which in ("cascade", "1"):
                self._apply_param("mode", 1)
                self.emit("OK mode=cascade")
            else:
                self.emit("ERR usage: mode single|cascade")
            return

        if cmd == "zero":
            self.yaw_deg = 0.0
            self.emit("OK yaw zeroed")
            return

        if cmd == "cal":
            if self.armed:
                self.emit("ERR disarm first (stop) before calibration")
                return
            self.emit("OK calibrating, keep still...")
            self.emit("OK gyro calibrated")
            return

        if cmd == "bench":
            enable = (args[0].lower() not in ("0", "off")) if args else (not self._bench)
            if enable:
                self._bench = True
                self.state = 4
                self.out_thr = int(self._params["idle"])
                self.out_rud = int(self._params["rudmid"])
                self.emit("OK bench on: use 'thr <us>' / 'rud <us>', idle after 1s")
            else:
                self._bench = False
                self.state = 1
                self.out_thr = int(self._params["idle"])
                self.out_rud = int(self._params["rudmid"])
                self.emit("OK bench off")
            return

        if cmd in ("thr", "rud"):
            if self.state != 4:
                self.emit("ERR bench mode required (bench on)")
                return
            if not args:
                self.emit("ERR usage: thr <us> / rud <us>")
                return
            value = max(1000, min(2000, int(float(args[0]))))
            if cmd == "thr":
                self.out_thr = value
            else:
                self.out_rud = value
            self.emit(f"OK {cmd}={value}us")
            return

        if cmd == "stop":
            self._bench = False
            self.armed = 0
            if self.state != 5:
                self.state = 1
            self.out_thr = int(self._params["idle"])
            self.out_rud = int(self._params["rudmid"])
            self.pid_us = 0
            self.emit("OK stopped (idle output)")
            return

        if cmd == "defaults":
            self._params = {name: spec[0] for name, spec in PARAMS.items()}
            self.flash.image = dict(self._params)
            self.flash.saves += 1
            self.emit("OK defaults (saved to flash)")
            return

        if cmd == "save":
            self.flash.image = dict(self._params)
            self.flash.saves += 1
            self.emit("OK saved to flash")
            return

        if cmd == "load":
            if self.flash.image is None:
                self.emit("ERR no valid params in flash (current kept)")
                return
            for name, value in self.flash.image.items():
                if name in PARAMS:
                    self._params[name] = float(value)
            self.emit("OK loaded from flash")
            return

        if cmd == "flash":
            self.emit(
                "$F,stored={stored},loaded={loaded},count={count},saves={saves}".format(
                    stored=int(self.flash.image is not None),
                    loaded=int(self._loaded_from_flash),
                    count=len(self.flash.image) if self.flash.image else 0,
                    saves=self.flash.saves,
                )
            )
            self.emit("OK flash")
            return

        if cmd == "reset":
            self.emit("OK resetting")
            return

        # 通用参数写法：<name> <value>（telemhz 也走这条路）
        if cmd in PARAMS and len(args) >= 1:
            try:
                self._apply_param(cmd, float(args[0]))
            except ValueError:
                self.emit("ERR bad value")
                return
            if cmd == "telemhz" and self._params[cmd] > 0:
                self._telem_last_hz = int(self._params[cmd])
            self.emit("OK " + self._param_reply(cmd))
            return

        self.emit(f"ERR unknown command: {tokens[0]} (try 'help')")

    # --------------------------------------------------------------- 测试辅助
    def param(self, name: str) -> float:
        return self._params[name]

    @property
    def tuning(self) -> bool:
        return self._tuning


# ---------------------------------------------------------------------------
# 可选：本地 TCP 服务器模式
#
# 目的：没有硬件、也没有串口时，仍然能验证 boatlink.connect_tcp（读线程按字节
# 切行、断开检测等）。实现方式是把 MockSerial 的"设备逻辑"接到 socket 上：
# 每个连接一个 MockSerial 实例（即每根网线一台"设备"），协议与串口模式完全一致。
# ---------------------------------------------------------------------------


class _TcpDevice(MockSerial):
    """把 MockSerial 的 emit 改写到 socket 上，其余逻辑原样复用。"""

    def __init__(self, send) -> None:
        self._send = send
        # 注意：父类构造会启动线程，所以 _send 必须先就位
        super().__init__(verbose=False)

    def emit(self, line: str) -> None:
        self._send((line + "\r\n").encode("ascii", errors="replace"))


class _TcpHandler(socketserver.BaseRequestHandler):
    """一个 TCP 客户端 = 一块模拟板子。"""

    def handle(self) -> None:
        conn = self.request
        conn.settimeout(0.2)
        send_lock = threading.Lock()

        def send(data: bytes) -> None:
            try:
                with send_lock:
                    conn.sendall(data)
            except OSError:
                pass  # 客户端已断开：丢弃即可，设备逻辑不该因此崩溃

        device = _TcpDevice(send)
        server = self.server  # type: ignore[assignment]
        server.register_client(conn)
        buffer = b""
        try:
            while not server.stopping.is_set():
                try:
                    chunk = conn.recv(1024)
                except (socket.timeout, TimeoutError):
                    continue
                except OSError:
                    break
                if not chunk:
                    break
                buffer += chunk
                while b"\n" in buffer:
                    raw, _, buffer = buffer.partition(b"\n")
                    line = raw.decode("ascii", errors="ignore").strip()
                    if line:
                        device.feed(line)
        finally:
            device.is_open = False  # 让心跳超时线程/遥测推送线程退出
            server.unregister_client(conn)
            try:
                conn.close()
            except OSError:
                pass


class _MockTcpServerImpl(socketserver.ThreadingTCPServer):
    """ThreadingTCPServer + 客户端连接登记（stop 时要把连接一起关掉）。"""

    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, address) -> None:
        super().__init__(address, _TcpHandler)
        self.stopping = threading.Event()
        self._clients_lock = threading.Lock()
        self._clients: List[socket.socket] = []

    def register_client(self, sock: socket.socket) -> None:
        with self._clients_lock:
            self._clients.append(sock)

    def unregister_client(self, sock: socket.socket) -> None:
        with self._clients_lock:
            if sock in self._clients:
                self._clients.remove(sock)

    def close_clients(self) -> None:
        with self._clients_lock:
            socks, self._clients = list(self._clients), []
        for sock in socks:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass


class MockTcpServer:
    """本地 TCP 模拟设备服务器（selftest 与命令行都可用）。

    用法::

        server = MockTcpServer(port=0)       # 0 = 让系统分配空闲端口
        port = server.start()
        ...
        server.stop()
    """

    def __init__(self, host: str = "127.0.0.1", port: int = 5765) -> None:
        self.host = host
        self.port = int(port)
        self._server: _MockTcpServerImpl | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> int:
        """启动监听并返回真实端口（port=0 时是系统分配的临时端口）。"""
        if self._server is not None:
            raise RuntimeError("MockTcpServer 已经在运行")
        try:
            self._server = _MockTcpServerImpl((self.host, self.port))
        except OSError as exc:
            raise OSError(f"模拟设备 TCP 服务器启动失败: {exc}") from exc
        actual = int(self._server.server_address[1])
        self._thread = threading.Thread(
            target=self._server.serve_forever, kwargs={"poll_interval": 0.05},
            name="mock-tcp-accept", daemon=True,
        )
        self._thread.start()
        return actual

    def stop(self) -> None:
        server, self._server = self._server, None
        if server is None:
            return
        server.stopping.set()
        server.close_clients()   # 先断开客户端，让对端立刻感知"设备掉线"
        server.shutdown()
        server.server_close()
        thread, self._thread = self._thread, None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)

    def __enter__(self) -> "MockTcpServer":
        self.start()
        return self

    def __exit__(self, *_exc) -> None:
        self.stop()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="模拟 ESP32BoatControl 设备（无硬件调试）：TCP 服务器模式",
    )
    parser.add_argument(
        "--tcp", nargs="?", const=5765, type=int, metavar="PORT",
        help="以 TCP 服务器模式运行并监听该端口（默认 5765）",
    )
    parser.add_argument("--host", default="0.0.0.0", help="监听地址（默认 0.0.0.0）")
    args = parser.parse_args(argv)

    if args.tcp is None:
        print("模拟设备脚本：默认无动作（被 import 时也不会启动任何线程）。")
        print("用法: python mock_device.py --tcp 5765")
        print("然后用: python cli.py --tcp 127.0.0.1:5765 --monitor")
        return 0

    if not (0 <= args.tcp < 65536):
        print(f"端口不合法: {args.tcp}")
        return 2
    server = MockTcpServer(args.host, args.tcp)
    try:
        port = server.start()
    except OSError as exc:
        print(f"启动失败: {exc}")
        return 1
    print(f"模拟设备 TCP 服务器已启动: {args.host}:{port}（Ctrl-C 退出）")
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n正在退出…")
    finally:
        server.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
