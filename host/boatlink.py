"""
boatlink.py — ESP32BoatControl 上位机「后端」：多传输链路、心跳、命令/响应、遥测解析。

设计要点
--------
* 设备端是**即插即调**：默认不发任何数据。上位机连上后由本模块周期性发 `hb` 心跳，
  设备收到第一行数据才进入调参模式并回 `$READY`，之后靠心跳维持；
  心跳停了约 1s，设备会自己退出调参模式并把输出收回安全态。协议本身没有变，
  ESP32 版固件只是在这套 ASCII 行协议上**向后兼容**地加了扩展帧。
* 四种链路，`link_kind` 记录当前是哪一种：
    - ``serial``：串口（pyserial，可选依赖），行为与原 STM32 版完全一致；
    - ``tcp``   ：WiFi 遥测/调参主链路（标准库 socket）；
    - ``udp``   ：只监听遥测的 UDP 链路（**单向，只收不发**，用于"只看不控"）；
    - ``ble``   ：蓝牙 Nordic UART Service（bleak，可选依赖）。
  四种链路对上层暴露同一个最小接口 ``write(bytes) -> int`` / ``readline() -> bytes`` /
  ``close()`` / 可选 ``in_waiting``，因此读线程、心跳线程、命令/响应、日志全部复用，
  不需要为每种链路各写一套。串口对象（pyserial.Serial）本来就是这个形状，直接复用。
* `$TLM` 是扩展遥测帧（``key=value``），比 `$HB` 多了 roll/pitch、网络、堆内存、
  控制周期等信息；`$HB` 保持 15 字段不变，两者都会刷新 link_ok。
* 多 IMU 支持（带 `$IMU` 帧的固件）：`$TLM` 末尾追加 `imus/fuse/kf`，另有 `$IMU` 帧描述
  "每个传感器槽位"（型号/总线/地址或 CS/是否读得到）。`$IMU` 是 `imu` 系列命令的
  应答帧，和 `$P` 一样在本模块内部被"吃掉"解析，不混进 request() 的人读行。
* 只依赖标准库 + 可选 pyserial/bleak；缺依赖时给出 ``pip install ...`` 的明确提示。

线程模型
--------
* reader 线程：不断 readline，解析 `$HB` / `$TLM` / `$NET` / `$READY` / `$P` / `$BYE`，
  其余行交给当前等待中的 request()；
* heartbeat 线程：每 HEARTBEAT_INTERVAL 秒发一次 `hb`（UDP 只读链路不心跳）；
* BLE 额外有一个后台线程跑 asyncio 事件循环（bleak 是 async 客户端）；
* 调用方（GUI/CLI/测试）通过 `request()` 发命令并等待 `OK` / `ERR`，同一时刻只允许一个请求。

参数表文件
----------
`save_params_file` / `load_params_file` 的格式**没有变**（仍是
``STM32BoatControl.params`` v1），这样 ESP32 版可以直接吃 STM32 版导出的参数表，
反之亦然。
"""

from __future__ import annotations

import asyncio
import csv
import json
import os
import socket
import threading
import time
from dataclasses import dataclass, replace
from typing import Callable, Dict, List, Optional

try:  # pyserial 不是硬依赖：测试时注入模拟串口即可
    import serial  # type: ignore
    from serial.tools import list_ports  # type: ignore
except Exception:  # pragma: no cover - 仅在缺依赖时走到
    serial = None  # type: ignore
    list_ports = None  # type: ignore

PROTOCOL_VERSION = 1

#: 心跳周期（秒），设备端超时是 1s，这里 0.2s 留足余量
HEARTBEAT_INTERVAL = 0.2
#: 超过这个时间没有收到 $HB / $TLM 就认为链路/调参模式丢失
LINK_TIMEOUT = 1.0

#: WiFi TCP 遥测默认端口（ESP32 固件里的默认值）
DEFAULT_TCP_PORT = 5765
#: UDP 广播遥测默认端口
DEFAULT_UDP_PORT = 5766

#: Nordic UART Service（NUS）：ESP32 侧 BLE 透传用的标准私有服务
NUS_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_RX_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  # 上位机 -> 设备（write）
NUS_TX_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  # 设备 -> 上位机（notify）

STATE_NAMES = {
    0: "INIT",
    1: "WAIT_ARM",
    2: "ARMED",
    3: "FAILSAFE",
    4: "BENCH",
    5: "FAULT",
}

MODE_NAMES = {0: "single", 1: "cascade"}

#: 支持的 IMU 型号（`$IMU` 的 type 字段）。`unknown` 只会在探测失败时出现，
#: 它不是"可配置型号"，所以不放进这份列表（`imu add` 时不能选它）。
IMU_TYPES = ["mpu6050", "mpu6500", "mpu9250", "lsm6ds3", "lsm6ds3trc"]
#: 型号显示名：GUI 列表/CLI 打印用；unknown 显示"未知"
IMU_TYPE_NAMES = {
    "mpu6050": "mpu6050",
    "mpu6500": "mpu6500",
    "mpu9250": "mpu9250",
    "lsm6ds3": "lsm6ds3",
    "lsm6ds3trc": "lsm6ds3trc",
    "unknown": "未知",
}
#: 两种总线：i2c 地址 / spi 片选
IMU_BUSES = ("i2c", "spi")
#: 融合模式（参数 fuse）：0=只用互补滤波，1=自动（≥2 个传感器才用卡尔曼），2=强制卡尔曼
FUSE_MODE_NAMES = {
    0: "互补滤波",
    1: "自动(≥2 用卡尔曼)",
    2: "强制卡尔曼",
}
#: 融合模式的短名（GUI 下拉/状态文字用）
FUSE_MODE_SHORT = {0: "互补滤波", 1: "自动", 2: "强制卡尔曼"}

#: 参数表文件格式标识（上位机保存/写入参数表用，与 STM32 版保持一致）
PARAM_FILE_FORMAT = "STM32BoatControl.params"
PARAM_FILE_VERSION = 1


class LinkError(RuntimeError):
    """链路层错误（未连接、超时、缺依赖、设备返回 ERR 等）。"""


@dataclass
class DeviceState:
    """一帧 `$HB` 或 `$TLM` 解析出的设备实时状态。

    前半部分是 `$HB` 的 15 个字段（旧版 GUI 依赖，字段名不能改）；
    后半部分是 `$TLM` 扩展字段。两种帧描述的是同一台设备，所以解析时会
    **以现有快照为底做合并**，只用本帧携带的字段覆盖，避免 $HB 把遥测字段清空。
    """

    # ---- $HB（协议不变）----
    proto: int = 0
    tuning: bool = False
    state: int = 0
    armed: bool = False
    imu_ok: bool = False
    rc_ok: bool = False
    rc_thr_us: int = 0
    rc_rud_us: int = 0
    out_thr_us: int = 0
    out_rud_us: int = 0
    yaw_rate_dps: float = 0.0
    yaw_deg: float = 0.0
    pid_us: int = 0
    uptime_s: int = 0
    received_at: float = 0.0

    # ---- $TLM 扩展遥测 ----
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    rate_setpoint_dps: float = 0.0
    rssi_dbm: int = 0
    tcp_clients: int = 0
    ble_on: bool = False
    heap_kb: int = 0
    loop_us: int = 0
    mode: int = 0
    firmware: str = ""

    # ---- $TLM 新增的多 IMU 摘要（带多 IMU 的固件；旧固件不带这三个 key）----
    #: 当前读取正常的 IMU 数量（`$TLM` 的 imus）。0 表示一个都读不到
    imu_count: int = 0
    #: 融合模式参数（`$TLM` 的 fuse）：0=互补 / 1=自动 / 2=强制卡尔曼
    fuse_mode: int = 0
    #: 本周期是否真的在用卡尔曼（`$TLM` 的 kf），由 fuse 与实际活跃数共同决定
    kf_active: bool = False

    #: 该快照是否包含过 $TLM 数据（只收到 $HB 时为 False，GUI 显示 "—"）
    has_tlm: bool = False
    #: 这一帧的来源："HB" 或 "TLM"（CSV 记录要区分）
    frame: str = "HB"
    #: 解析时的墙钟时间（time.time()，CSV 时间戳用；received_at 是 monotonic）
    wall_time: float = 0.0

    @property
    def state_name(self) -> str:
        return STATE_NAMES.get(self.state, f"?{self.state}")

    @property
    def mode_name(self) -> str:
        return MODE_NAMES.get(self.mode, f"?{self.mode}")


class _Response:
    """一次 request() 的响应收集器。"""

    def __init__(self) -> None:
        self.lines: List[str] = []
        self.done = threading.Event()


# ---------------------------------------------------------------------------
# 传输对象
#
# 统一的最小接口（与 pyserial.Serial 的形状对齐）：
#     write(bytes) -> int
#     readline()   -> bytes        # 超时无数据返回 b""
#     close()
#     in_waiting                   # 可选（属性）
#     readonly                     # 可选，True 表示只读链路
#     closed                       # 可选，True 表示对端已关闭/本地已关闭
# ---------------------------------------------------------------------------


class TcpTransport:
    """TCP socket 传输：WiFi 遥测/调参主链路。

    为什么 readline 要自己按字节累积：socket 是字节流，一次 recv 可能拿到半行，
    也可能一次拿到好几行。这里把收到的字节放进缓冲区，只按 b"\\n" 切行，
    和 pyserial 的 readline 语义一致，上层读线程完全不用改。
    socket 设了读超时，所以没数据时 readline 会定期返回 b""——既不会忙等，
    也让读线程有机会检查"对端已关闭"和停止标志。
    """

    readonly = False

    def __init__(
        self,
        host: str,
        port: int = DEFAULT_TCP_PORT,
        timeout: float = 3.0,
        read_timeout: float = 0.2,
    ) -> None:
        self.host = str(host)
        self.port = int(port)
        self.read_timeout = float(read_timeout)
        self.closed = False
        self._buf = bytearray()
        try:
            # create_connection 自带"连接超时"，DNS 解析也受它约束
            self._sock = socket.create_connection((self.host, self.port), timeout=timeout)
        except OSError as exc:
            raise LinkError(f"TCP 连接 {self.host}:{self.port} 失败: {exc}") from exc
        try:
            # 遥测是高频小包，关掉 Nagle 降低延迟（失败也不影响功能）
            self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:  # pragma: no cover - 个别平台/协议栈不支持
            pass
        self._sock.settimeout(self.read_timeout)

    @property
    def in_waiting(self) -> int:
        return len(self._buf)

    def write(self, data: bytes) -> int:
        if self.closed:
            raise LinkError("TCP 链路已关闭")
        try:
            self._sock.sendall(data)
        except OSError as exc:
            self.closed = True
            raise LinkError(f"TCP 写入失败: {exc}") from exc
        return len(data)

    def readline(self) -> bytes:
        while True:
            index = self._buf.find(b"\n")
            if index >= 0:
                line = bytes(self._buf[: index + 1])
                del self._buf[: index + 1]
                return line
            try:
                chunk = self._sock.recv(4096)
            except (socket.timeout, TimeoutError):
                return b""  # 读超时：把控制权还给读线程
            except OSError:
                self.closed = True
                return b""
            if not chunk:
                # recv 返回空 = 对端正常关闭（设备重启/掉线）
                self.closed = True
                return b""
            self._buf.extend(chunk)

    def close(self) -> None:
        self.closed = True
        try:
            self._sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self._sock.close()
        except OSError:
            pass


class UdpTransport:
    """UDP 遥测监听：**只收不发**。

    设备侧开启 UDP 广播后会把 `$TLM` 广播到 5766 端口；这个传输只绑定本地端口
    收数据，write() 直接返回 0（不伪造成功），BoatLink.send() 还会再拦一道并
    在日志里说明"UDP 为只读链路"。这样"只看遥测、不控制"是结构上保证的。
    """

    readonly = True

    def __init__(
        self,
        port: int = DEFAULT_UDP_PORT,
        bind_host: str = "0.0.0.0",
        read_timeout: float = 0.2,
    ) -> None:
        self.read_timeout = float(read_timeout)
        self.closed = False
        self._buf = bytearray()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self._sock.bind((bind_host, int(port)))
        except OSError as exc:
            try:
                self._sock.close()
            finally:
                raise LinkError(f"UDP 端口 {port} 绑定失败: {exc}") from exc
        self._sock.settimeout(self.read_timeout)
        self.port = int(self._sock.getsockname()[1])
        self.bind_host = bind_host

    @property
    def in_waiting(self) -> int:
        return len(self._buf)

    def write(self, data: bytes) -> int:  # noqa: ARG002 - 只读链路，参数不使用
        return 0

    def readline(self) -> bytes:
        while True:
            index = self._buf.find(b"\n")
            if index >= 0:
                line = bytes(self._buf[: index + 1])
                del self._buf[: index + 1]
                return line
            try:
                data, _addr = self._sock.recvfrom(4096)
            except (socket.timeout, TimeoutError):
                return b""
            except OSError:
                self.closed = True
                return b""
            if not data:
                continue
            # 设备可能一次广播多行（或半行），与 TCP 一样只按换行切
            self._buf.extend(data)

    def close(self) -> None:
        self.closed = True
        try:
            self._sock.close()
        except OSError:
            pass


class BleTransport:
    """BLE 传输：Nordic UART Service（NUS）透传。

    bleak 是 asyncio 客户端，而本项目的读线程是同步阻塞模型，所以这里起一个
    后台线程跑独立的事件循环：连接、订阅 notify 都在那个 loop 里做；notify 到的
    字节追加进缓冲区，readline() 从缓冲区切行。write() 用
    run_coroutine_threadsafe 把写操作丢回 loop，并等待结果。

    没有 bleak 时**立即**抛 LinkError（不会卡住），提示 ``pip install bleak``。
    """

    readonly = False

    def __init__(
        self,
        name: str = "ESP32BoatControl",
        timeout: float = 10.0,
        read_timeout: float = 0.2,
    ) -> None:
        try:  # 缺依赖时在构造阶段就失败，GUI/CLI 能给出明确提示
            import bleak  # noqa: F401
        except Exception as exc:  # pragma: no cover - 本机环境就是这条路径
            raise LinkError("BLE 需要 bleak：pip install bleak（当前环境未安装）") from exc

        self.name = str(name)
        self.timeout = float(timeout)
        self.read_timeout = float(read_timeout)
        self.closed = False
        self._buffer = bytearray()
        self._cond = threading.Condition()
        self._stop = threading.Event()
        self._connected = threading.Event()
        self._error: Optional[BaseException] = None
        self._client = None
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run_loop, name="boatlink-ble", daemon=True)
        self._thread.start()
        # 扫描 + 连接可能花掉整个 timeout，再留 2s 余量避免误报超时
        if not self._connected.wait(self.timeout + 2.0):
            self.close()
            raise LinkError(f"BLE 连接超时: {self.name}")
        if self._error is not None:
            self.close()
            raise LinkError(f"BLE 连接失败: {self._error}")

    @property
    def in_waiting(self) -> int:
        with self._cond:
            return len(self._buffer)

    # ---------------------------------------------------------- asyncio 侧
    def _run_loop(self) -> None:
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._async_main())
        except BaseException as exc:  # noqa: BLE001 - 任何失败都要让构造方看到
            self._error = exc
            self.closed = True
            self._connected.set()  # 唤醒构造函数，由它在主线程抛 LinkError
        finally:
            try:
                self._loop.close()
            except Exception:  # pragma: no cover
                pass

    async def _async_main(self) -> None:
        from bleak import BleakClient, BleakScanner

        device = await BleakScanner.find_device_by_name(self.name, timeout=self.timeout)
        if device is None:
            raise LinkError(f"未找到 BLE 设备: {self.name}")
        client = BleakClient(device, timeout=self.timeout)
        await client.connect()
        self._client = client
        await client.start_notify(NUS_TX_UUID, self._on_notify)
        self._connected.set()
        # 一直挂着，直到 close() 置位 _stop
        while not self._stop.is_set():
            await asyncio.sleep(0.05)
        try:
            await client.stop_notify(NUS_TX_UUID)
        except Exception:  # pragma: no cover - 断开过程中失败无所谓
            pass
        try:
            await client.disconnect()
        except Exception:  # pragma: no cover
            pass

    def _on_notify(self, _sender, data: bytearray) -> None:
        """bleak 的 notify 回调（在 loop 线程里执行）：只管进缓冲区 + 唤醒读者。"""
        with self._cond:
            self._buffer.extend(bytes(data))
            self._cond.notify_all()

    # -------------------------------------------------------------- 同步接口
    def write(self, data: bytes) -> int:
        client = self._client
        if client is None or self.closed:
            raise LinkError("BLE 链路未连接")
        try:
            future = asyncio.run_coroutine_threadsafe(
                client.write_gatt_char(NUS_RX_UUID, data, response=False), self._loop
            )
            future.result(timeout=3.0)
        except Exception as exc:  # noqa: BLE001
            self.closed = True
            raise LinkError(f"BLE 写入失败: {exc}") from exc
        return len(data)

    def readline(self) -> bytes:
        deadline = time.monotonic() + self.read_timeout
        with self._cond:
            while True:
                index = self._buffer.find(b"\n")
                if index >= 0:
                    line = bytes(self._buffer[: index + 1])
                    del self._buffer[: index + 1]
                    return line
                if self.closed or self._stop.is_set():
                    return b""
                remain = deadline - time.monotonic()
                if remain <= 0:
                    return b""
                # 分段等待：close() 会 notify，能立刻退出
                self._cond.wait(min(remain, 0.1))

    def close(self) -> None:
        self.closed = True
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        thread = self._thread
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=2.0)


class BoatLink:
    """多传输链路 + 调参协议客户端。"""

    def __init__(
        self,
        on_state: Optional[Callable[[DeviceState], None]] = None,
        on_log: Optional[Callable[[str], None]] = None,
        heartbeat_interval: float = HEARTBEAT_INTERVAL,
    ) -> None:
        self._on_state = on_state
        self._on_log = on_log
        self.heartbeat_interval = heartbeat_interval

        self._transport = None
        self._reader: Optional[threading.Thread] = None
        self._hb_thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._write_lock = threading.Lock()
        self._req_lock = threading.Lock()
        self._pending: Optional[_Response] = None
        self._hb_cond = threading.Condition()
        self._hb_enabled = True

        self.connected = False
        self.tuning = False
        self.proto = 0
        self.firmware = ""
        self.param_count = 0
        self.device = DeviceState()
        self.params: Dict[str, float] = {}
        #: 最近一帧 $NET 的解析结果（net_info() 用它）
        self.net: Dict[str, object] = {}
        #: 最近一帧 $IMU 的解析结果（imu_info() 与 GUI 的 IMU 分组用它）
        self.imu: Dict[str, object] = empty_imu()
        #: 收到过几帧 $IMU：命令成功与否靠它判断（$IMU 不放进 response.lines）
        self._imu_seq = 0
        #: 当前链路类型："serial" / "tcp" / "udp" / "ble"；未连接时为空串
        self.link_kind = ""
        self._last_hb_mono = 0.0
        self._last_tlm_mono = 0.0

    def set_callbacks(
        self,
        on_state: Optional[Callable[[DeviceState], None]] = None,
        on_log: Optional[Callable[[str], None]] = None,
    ) -> None:
        """替换状态/日志回调（GUI 复用外部创建的 link 时用）。"""
        if on_state is not None:
            self._on_state = on_state
        if on_log is not None:
            self._on_log = on_log

    # ------------------------------------------------------------------ 端口
    @staticmethod
    def list_ports() -> List[tuple]:
        """返回 [(设备名, 描述), ...]，无 pyserial 时返回空列表。"""
        if list_ports is None:
            return []
        return [(p.device, p.description) for p in list_ports.comports()]

    # ------------------------------------------------------------------ 连接
    def connect(self, port: Optional[str] = None, baud: int = 115200, transport=None) -> None:
        """打开串口并启动读线程 / 心跳线程（原始行为，保持向下兼容）。

        :param port:  串口名，例如 "COM3"；注入 transport 时可为 None
        :param baud:  波特率，固件固定 115200
        :param transport: 可选，注入自定义传输对象（测试用 MockSerial / 自定义实现）
        """
        if transport is not None:
            self._start_io(transport, "serial", f"已接入传输对象: {type(transport).__name__}")
            return
        if serial is None or not port:
            raise LinkError("pyserial 未安装或未指定串口：pip install pyserial")
        try:
            transport = serial.Serial(port, baud, timeout=0.05)
        except Exception as exc:  # noqa: BLE001 - 串口异常种类多（占用/不存在/权限）
            raise LinkError(f"打开串口 {port} 失败: {exc}") from exc
        self._start_io(transport, "serial", f"串口已打开: {port} @ {baud} 8N1")

    def connect_tcp(
        self,
        host: str,
        port: int = DEFAULT_TCP_PORT,
        timeout: float = 3.0,
    ) -> None:
        """连接 WiFi 遥测/调参主链路（TCP socket）。

        ESP32 默认在 AP 模式监听 5765 端口，所以 ``connect_tcp("192.168.4.1")``
        就是最常见用法；mDNS 名字（如 ``boat.local``）取决于网络环境是否支持。
        """
        transport = TcpTransport(host, int(port), timeout=timeout)
        self._start_io(transport, "tcp", f"TCP 已连接: {host}:{int(port)}")

    def connect_udp(self, port: int = DEFAULT_UDP_PORT, bind_host: str = "0.0.0.0") -> None:
        """监听 UDP 遥测（**只收不发**）。用于"只看遥测、不控制"。

        该链路下 ``send()`` 返回 False、``request()`` 直接抛 LinkError，
        心跳线程也不会启动——UDP 只是被动接收设备广播的 `$TLM`。
        """
        transport = UdpTransport(int(port), bind_host)
        self._start_io(transport, "udp", f"UDP 遥测监听: {bind_host}:{transport.port}（只读链路）")

    def connect_ble(self, name: str = "ESP32BoatControl", timeout: float = 10.0) -> None:
        """通过 BLE（Nordic UART Service）连接。

        没有 bleak 时抛 LinkError 并提示 ``pip install bleak``；不会阻塞等待。
        """
        transport = BleTransport(name=name, timeout=timeout)
        self._start_io(transport, "ble", f"BLE 已连接: {name}")

    def _start_io(self, transport, kind: str, message: str) -> None:
        """所有链路共用的启动流程：装传输、开读线程、开心跳线程。"""
        if self.connected:
            self.disconnect()

        self._transport = transport
        self.link_kind = kind
        # UDP 是只读广播接收链路：发心跳既没意义也没回包，直接关掉
        self._hb_enabled = kind != "udp"
        self._stop.clear()
        self._last_hb_mono = 0.0
        self._last_tlm_mono = 0.0
        self.device = DeviceState()
        self.net = {}
        self.imu = empty_imu()
        self.tuning = False
        self.connected = True

        self._log(message)  # 先记日志，再把线程跑起来（保证日志顺序好看）
        self._reader = threading.Thread(target=self._read_loop, name="boatlink-reader", daemon=True)
        self._reader.start()
        self._hb_thread = threading.Thread(target=self._heartbeat_loop, name="boatlink-hb", daemon=True)
        self._hb_thread.start()

    def disconnect(self) -> None:
        self._stop.set()
        with self._hb_cond:
            self._hb_cond.notify_all()
        for thread in (self._reader, self._hb_thread):
            if thread is not None and thread.is_alive() and thread is not threading.current_thread():
                thread.join(timeout=0.5)
        self._reader = None
        self._hb_thread = None
        transport, self._transport = self._transport, None
        if transport is not None:
            try:
                transport.close()
            except Exception:
                pass
        self.connected = False
        self.tuning = False
        # 断开后 link_ok 立即变 False（否则会残留最后一帧心跳的 1s 有效期）
        self._last_hb_mono = 0.0
        self._last_tlm_mono = 0.0
        self._log(f"链路已关闭（{LINK_KIND_NAMES.get(self.link_kind, self.link_kind) or '未知'}）")

    # -------------------------------------------------------------- 链路状态
    @property
    def link_ok(self) -> bool:
        """最近一次心跳/遥测是否还在有效期内（说明设备仍在调参模式）。"""
        return (self._last_hb_mono > 0.0) and ((time.monotonic() - self._last_hb_mono) <= LINK_TIMEOUT)

    @property
    def readonly(self) -> bool:
        """当前链路是否只读（UDP 监听模式）。"""
        return bool(getattr(self._transport, "readonly", False))

    # -------------------------------------------------------------- 收发接口
    def send(self, line: str) -> bool:
        """发一行 ASCII 命令（自动追加换行）。

        只读链路（UDP）返回 False 并记日志——绝不假装发送成功。
        """
        if not self.connected or self._transport is None:
            return False
        if self.readonly:
            self._log(f"当前为只读链路（{LINK_KIND_NAMES.get(self.link_kind, self.link_kind)}），"
                      f"命令未发送: {line.strip()}")
            return False
        payload = (line.strip() + "\n").encode("ascii", errors="ignore")
        try:
            with self._write_lock:
                self._transport.write(payload)  # type: ignore[union-attr]
        except Exception as exc:  # pragma: no cover - 硬件相关
            self._log(f"写链路失败: {exc}")
            return False
        self._log("-> " + line.strip())
        return True

    def request(self, command: str, timeout: float = 1.5) -> List[str]:
        """发命令并等待 `OK` / `ERR`，返回期间收到的所有行。"""
        if not self.connected:
            raise LinkError("链路未连接")
        if self.readonly:
            raise LinkError("UDP 链路为只读（仅监听遥测），不能发送命令")
        with self._req_lock:
            pending = _Response()
            self._pending = pending
            try:
                if not self.send(command):
                    raise LinkError("发送失败")
                if not pending.done.wait(timeout):
                    raise LinkError(f"命令超时: {command}")
                return list(pending.lines)
            finally:
                self._pending = None

    def _request_checked(self, command: str, timeout: float = 1.5) -> List[str]:
        """request() 的加强版：响应里出现 `ERR` 就抛 LinkError。"""
        lines = self.request(command, timeout=timeout)
        for line in lines:
            if line.startswith("ERR"):
                raise LinkError(line)
        return lines

    # -------------------------------------------------------------- 高层封装
    def hello(self) -> dict:
        """握手（也会让设备进入调参模式）。"""
        self.request("hello", timeout=1.0)
        return {"proto": self.proto, "firmware": self.firmware, "params": self.param_count}

    def heartbeat(self) -> None:
        self.send("hb")

    def dump_params(self, timeout: float = 3.0) -> Dict[str, float]:
        """读取全部参数（设备回 `$P,名字,数值` 若干行 + `OK dump N`）。"""
        self.params.clear()
        lines = self.request("dump", timeout=timeout)
        if not any(line.startswith("OK dump") for line in lines):
            raise LinkError("dump 未收到完整确认")
        return dict(self.params)

    def get_param(self, name: str) -> float:
        lines = self.request(f"get {name}", timeout=1.0)
        for line in lines:
            if line.startswith("ERR"):
                raise LinkError(line)
            if line.startswith("OK ") and "=" in line:
                return float(line.split("=", 1)[1])
        raise LinkError(f"get {name} 无有效响应")

    def set_param(self, name: str, value) -> float:
        lines = self.request(f"set {name} {_fmt_value(value)}", timeout=1.0)
        for line in lines:
            if line.startswith("ERR"):
                raise LinkError(line)
            if line.startswith("OK ") and "=" in line:
                actual = float(line.split("=", 1)[1])
                self.params[name] = actual
                return actual
        raise LinkError(f"set {name} 无有效响应")

    def set_mode(self, mode) -> None:
        text = "single" if mode in (0, "0", "single") else "cascade"
        self.request(f"mode {text}", timeout=1.0)

    def bench(self, enable: bool) -> None:
        self.request(f"bench {'on' if enable else 'off'}", timeout=1.0)

    def drive(self, throttle_us: Optional[int] = None, rudder_us: Optional[int] = None) -> None:
        """台架模式下直接指定输出（不做响应等待，避免滑块拖动卡顿）。"""
        if throttle_us is not None:
            self.send(f"thr {int(throttle_us)}")
        if rudder_us is not None:
            self.send(f"rud {int(rudder_us)}")

    def stop(self) -> None:
        self.request("stop", timeout=1.0)

    def calibrate(self) -> None:
        """陀螺零偏校准（设备会阻塞约 0.4s，需要船体静止且未解锁）。"""
        self.request("cal", timeout=3.0)

    def zero_yaw(self) -> None:
        self.request("zero", timeout=1.0)

    def defaults(self) -> None:
        """恢复出厂参数（固件会同时写入板载 Flash）。"""
        self.request("defaults", timeout=1.5)

    # ------------------------------------------------------------ 遥测扩展
    def get_tlm(self, timeout: float = 1.5) -> DeviceState:
        """发 `tlm` 让设备立即回一帧 `$TLM`，返回解析后的状态。

        为什么要自己等一帧、而不用 `request()`：ESP32 固件的 `tlm` 命令只回 `$TLM`
        （没有 `OK tlm`，和 `hb` 一样是"帧应答"），用 `request()` 只能等到超时。
        这里发完命令后等"新的一帧遥测"到达，兼容"只回帧"和"帧 + OK"两种固件。
        """
        before = self._last_tlm_mono
        if not self.send("tlm"):
            raise LinkError("tlm 发送失败")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._last_tlm_mono > before:
                return self.device
            time.sleep(0.005)
        raise LinkError("tlm 无有效 $TLM 响应")

    def net_info(self, timeout: float = 2.0) -> Dict[str, object]:
        """发 `net` 取回网络状态：mode/ip/port/clients/rssi/ble_on/ble_conn/ssid。"""
        self.net = {}
        lines = self.request("net", timeout=timeout)
        for line in lines:
            if line.startswith("ERR"):
                raise LinkError(line)
            if line.startswith("$NET,"):
                self._handle_net(line)
        if not self.net:
            raise LinkError("net 无有效 $NET 响应")
        return dict(self.net)

    # ------------------------------------------------------------ 多 IMU 配置
    #
    # 协议要点（docs/IMU_PROTOCOL.md 第 6 节）：
    #   `imu` 系列命令的应答是 "`$IMU` 帧 + `OK imu ...`"，`imu info <i>` 例外
    #   （只回一行人读文本 `OK imu[i] ...`）。`$IMU` 帧已经像 `$P` 一样在
    #   `_dispatch` 里被吃掉并解析进 `self.imu`，所以这里 request() 返回的
    #   只有 OK/ERR，`self.imu` 才是传感器列表的真相。
    #
    # 所有方法都返回"本次应答后的状态快照"，GUI 拿到就直接重画列表，不必
    # 再发一次 `imu` 查询（少一次往返，也避免状态在两次查询之间变化）。

    @property
    def imu_sensors(self) -> List[Dict[str, object]]:
        """只读副本：当前 `$IMU` 里的传感器槽位列表（按 index 升序）。"""
        return [dict(sensor) for sensor in self.imu.get("sensors", [])]  # type: ignore[arg-type]

    def imu_snapshot(self) -> Dict[str, object]:
        """返回 self.imu 的深一层浅拷贝（sensors 也复制，GUI 线程读安全）。"""
        snapshot = dict(self.imu)
        snapshot["sensors"] = self.imu_sensors
        return snapshot

    def imu_info(self, timeout: float = 2.0) -> Dict[str, object]:
        """发 `imu` 读传感器列表与融合状态。"""
        return self._imu_request("imu", timeout=timeout)

    def imu_scan(self, timeout: float = 3.0) -> Dict[str, object]:
        """发 `imu scan`：重新探测（自动模式）或重新校验（手工模式）。"""
        return self._imu_request("imu scan", timeout=timeout)

    def imu_auto(self, timeout: float = 3.0) -> Dict[str, object]:
        """发 `imu auto`：清除手工配置、回到上电自动探测。"""
        return self._imu_request("imu auto", timeout=timeout)

    def imu_add(self, bus: str, pin, imu_type: str, timeout: float = 3.0) -> Dict[str, object]:
        """手工添加一个传感器（立即写 NVS 并重新校验）。

        :param bus: ``"i2c"`` 或 ``"spi"``
        :param pin: I2C 地址（``68`` / ``0x6a`` / ``106``）或 SPI 的 CS 号（``4``）
        :param imu_type: ``mpu6050`` / ``mpu6500`` / ``mpu9250`` / ``lsm6ds3`` / ``lsm6ds3trc``

        参数在本地先校验/规范化，避免把明显写错的东西发到设备上才发现
        （设备会回 `ERR imu: unknown type`，但那样用户还得再看一遍日志）。
        """
        bus_text = str(bus or "").strip().lower()
        type_text = str(imu_type or "").strip().lower()
        if bus_text not in IMU_BUSES:
            raise ValueError(f"总线只能是 i2c 或 spi: {bus!r}")
        if type_text not in IMU_TYPES:
            raise ValueError(f"不支持的传感器型号: {imu_type!r}（可选 {', '.join(IMU_TYPES)}）")
        pin_text = normalize_imu_pin(bus_text, pin)
        # 为什么 I2C 地址下发时要额外加 0x：固件的 app_parse_u8() 先按
        # strtoul(..., 0) 解析，裸写的 "68"/"69" 会被当成**十进制** 68/69
        # （=0x44/0x45），并不是协议里说的 0x68/0x69；只有带字母的 "6a"/"6b"
        # 才会落到十六进制分支。加 0x 前缀后两种固件实现都不会有歧义。
        # 显示仍用 normalize_imu_pin 的裸十六进制（与 $IMU 回读一致）。
        wire_pin = f"0x{pin_text}" if bus_text == "i2c" else pin_text
        return self._imu_request(f"imu add {bus_text} {wire_pin} {type_text}", timeout=timeout)

    def imu_del(self, index, timeout: float = 3.0) -> Dict[str, object]:
        """删除手工配置里的第 index 项（0 起，对应 `$IMU` 里的 s<i>）。"""
        try:
            value = int(index)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"索引必须是整数: {index!r}") from exc
        if value < 0:
            raise ValueError(f"索引不能为负: {value}")
        return self._imu_request(f"imu del {value}", timeout=timeout)

    def imu_detail(self, index, timeout: float = 2.0) -> str:
        """发 `imu info <i>`，返回设备给的人读文本（`OK imu[i] ...`）。"""
        try:
            value = int(index)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"索引必须是整数: {index!r}") from exc
        if value < 0:
            raise ValueError(f"索引不能为负: {value}")
        lines = self._request_checked(f"imu info {value}", timeout=timeout)
        return "\n".join(lines)

    def _imu_request(self, command: str, timeout: float = 2.0) -> Dict[str, object]:
        """发一条 imu 命令并按"有没有收到新的 $IMU 帧"判断应答是否完整。

        为什么用 `_imu_seq` 而不是看 response.lines：`$IMU` 帧被 `_dispatch`
        吃掉后不进 response，正常情况下 response 里只有 `OK imu ...` 一行；
        如果设备只回 OK 却没发帧（或旧固件把命令当未知命令但回了 OK），
        光看 OK 会误判成功，所以必须确认帧真的刷新了。
        """
        before = self._imu_seq
        self._request_checked(command, timeout=timeout)
        if self._imu_seq == before:
            raise LinkError(f"{command} 未收到 $IMU 应答")
        return self.imu_snapshot()

    def set_wifi(self, ssid: str, password: str = "") -> None:
        """保存 WiFi 账号并让设备重连。

        设备端命令按空格分词，所以 SSID/密码里不能有空格（协议限制，提前校验
        比让设备回 ERR 更友好）。密码允许为空（开放网络），格式为
        ``wifi <ssid> <pass>``。
        """
        ssid = (ssid or "").strip()
        password = (password or "").strip()
        if not ssid:
            raise LinkError("SSID 不能为空")
        if " " in ssid or " " in password:
            raise LinkError("SSID / 密码不能包含空格（设备端命令按空格分词）")
        command = f"wifi {ssid} {password}".rstrip()
        self._request_checked(command, timeout=5.0)

    def wifi_enable(self, enable: bool) -> None:
        """``wifi on`` / ``wifi off``。"""
        self._request_checked(f"wifi {'on' if enable else 'off'}", timeout=3.0)

    def ble_enable(self, enable: bool) -> None:
        """``ble on`` / ``ble off``。"""
        self._request_checked(f"ble {'on' if enable else 'off'}", timeout=3.0)

    def set_telemetry(self, hz) -> int:
        """设置主动遥测推送频率（0~50Hz，0 = 关闭推送），返回实际生效值。"""
        try:
            value = int(round(float(hz)))
        except (TypeError, ValueError) as exc:
            raise LinkError(f"遥测频率不合法: {hz!r}") from exc
        value = max(0, min(50, value))
        if value == 0:
            self._request_checked("telem off", timeout=1.5)
        else:
            self._request_checked(f"telem {value}", timeout=1.5)
        return value

    def set_udp_broadcast(self, enable: bool) -> None:
        """``udpb on`` / ``udpb off``：设备 UDP 广播遥测开关。"""
        self._request_checked(f"udpb {'on' if enable else 'off'}", timeout=1.5)

    # ---------------------------------------------------------- 板载 Flash 存储
    def save_flash(self) -> None:
        """把设备当前参数写入板载 Flash（掉电保存）。"""
        self._request_checked("save", timeout=2.0)

    def load_flash(self) -> None:
        """让设备从板载 Flash 重新载入参数（放弃未保存改动）。"""
        self._request_checked("load", timeout=2.0)

    def flash_info(self) -> Dict[str, int]:
        """读取板载参数存储状态：{stored, loaded, count, saves}。"""
        lines = self.request("flash", timeout=1.0)
        for line in lines:
            if line.startswith("$F,"):
                info: Dict[str, int] = {}
                for item in line[3:].split(","):
                    key, _, value = item.partition("=")
                    try:
                        info[key.strip()] = int(float(value))
                    except ValueError:
                        continue
                return info
        return {}

    # ------------------------------------------------------------ 参数表文件
    def save_params_to_file(self, path: str) -> Dict[str, float]:
        """把设备当前参数表保存成文件，返回实际保存的参数。"""
        params = self.dump_params()
        save_params_file(path, params, {"proto": self.proto, "firmware": self.firmware})
        return params

    def apply_params_from_file(self, path: str) -> tuple:
        """把参数表文件写入设备，返回 (成功写入的名字列表, 设备不认识的参数列表)。"""
        params = load_params_file(path)
        known = self.dump_params()
        applied: List[str] = []
        skipped: List[str] = []
        for name, value in params.items():
            if name not in known:
                skipped.append(name)
                continue
            self.set_param(name, value)
            applied.append(name)
        return applied, skipped

    def reset(self) -> None:
        self.request("reset", timeout=1.0)

    def leave_tuning(self) -> None:
        """主动让设备退出调参模式（拔线之外更优雅的方式）。"""
        self.send("bye")

    # -------------------------------------------------------------- 内部线程
    def _read_loop(self) -> None:
        transport = self._transport
        while not self._stop.is_set():
            try:
                raw = transport.readline()  # type: ignore[union-attr]
            except Exception as exc:  # pragma: no cover - 硬件相关
                if not self._stop.is_set():
                    self._log(f"读链路异常: {exc}")
                break
            if not raw:
                # 传输层报告"对端已关闭"（TCP recv 返回空 / BLE 断开）就收尾，
                # 避免读线程空转、也避免 link_ok 假装还活着。
                if getattr(transport, "closed", False) and not self._stop.is_set():
                    self._log("链路已被对端关闭")
                    self.connected = False
                    self._last_hb_mono = 0.0
                    self._last_tlm_mono = 0.0
                    break
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if line:
                self._dispatch(line)

    def _heartbeat_loop(self) -> None:
        while not self._stop.is_set():
            # UDP 只读链路不心跳：设备根本不看这条链路，发出去也没人应答
            if self.connected and self._hb_enabled:
                self.send("hb")
            with self._hb_cond:
                self._hb_cond.wait(timeout=self.heartbeat_interval)

    def _dispatch(self, line: str) -> None:
        if line.startswith("$HB,"):
            self._handle_heartbeat(line)
            return

        if line.startswith("$TLM,"):
            self._handle_telemetry(line)
            return

        if line.startswith("$IMU,"):
            # $IMU 是 imu 系列命令的应答帧，地位与 $P 相同：解析进 self.imu 后
            # **直接返回**，不塞进 pending.lines。否则 request('imu') 的返回值里
            # 会混进一帧机器格式，调用方还得自己过滤；更重要的是 $IMU 必须在
            # OK 之前被吃掉，request() 才能干净地在 OK 处结束。
            self._handle_imu(line)
            return

        if line.startswith("$NET,"):
            # $NET 是 `net` 命令的应答帧：解析进 self.net，同时也放进 pending，
            # 这样 request('net') 的调用方在返回值里能看到原始帧。
            self._handle_net(line)
            if self._pending is not None:
                self._pending.lines.append(line)
            return

        if line.startswith("$READY,"):
            parts = line.split(",")
            # 字段固定：$READY,proto,fw,param_count
            self.proto = _to_int(parts[1]) if len(parts) > 1 else 0
            self.firmware = parts[2] if len(parts) > 2 else ""
            self.param_count = _to_int(parts[3]) if len(parts) > 3 else 0
            self.tuning = True
            self._log(f"设备已进入调参模式 (proto={self.proto}, fw={self.firmware}, params={self.param_count})")
            return

        if line.startswith("$BYE,"):
            self.tuning = False
            self._log(f"设备退出调参模式: {line[5:]}")
            return

        if line.startswith("$P,"):
            parts = line.split(",", 2)
            if len(parts) == 3:
                try:
                    self.params[parts[1]] = float(parts[2])
                except ValueError:
                    self._log(f"参数解析失败: {line}")
            return

        if self._pending is not None:
            self._pending.lines.append(line)
            if line.startswith("OK") or line.startswith("ERR"):
                self._pending.done.set()
            return

        self._log("<- " + line)

    def _handle_heartbeat(self, line: str) -> None:
        parts = line.split(",")
        # $HB,proto,tuning,state,armed,imu,rcok,rcT,rcR,outT,outR,gz10,yaw10,pid,uptime
        if len(parts) < 15:
            self._log(f"心跳字段不足: {line}")
            return
        now = time.monotonic()
        state = DeviceState(
            proto=_to_int(parts[1]),
            tuning=bool(_to_int(parts[2])),
            state=_to_int(parts[3]),
            armed=bool(_to_int(parts[4])),
            imu_ok=bool(_to_int(parts[5])),
            rc_ok=bool(_to_int(parts[6])),
            rc_thr_us=_to_int(parts[7]),
            rc_rud_us=_to_int(parts[8]),
            out_thr_us=_to_int(parts[9]),
            out_rud_us=_to_int(parts[10]),
            yaw_rate_dps=_to_int(parts[11]) / 10.0,
            yaw_deg=_to_int(parts[12]) / 10.0,
            pid_us=_to_int(parts[13]),
            uptime_s=_to_int(parts[14]),
            received_at=now,
            wall_time=time.time(),
            frame="HB",
        )
        # $HB 不带扩展字段：把上一帧 $TLM 的扩展字段继承过来，避免只收到心跳时
        # GUI 的遥测面板被"清空"（两种帧描述的是同一台设备）。
        if self.device.has_tlm:
            state.roll_deg = self.device.roll_deg
            state.pitch_deg = self.device.pitch_deg
            state.rate_setpoint_dps = self.device.rate_setpoint_dps
            state.rssi_dbm = self.device.rssi_dbm
            state.tcp_clients = self.device.tcp_clients
            state.ble_on = self.device.ble_on
            state.heap_kb = self.device.heap_kb
            state.loop_us = self.device.loop_us
            state.mode = self.device.mode
            state.firmware = self.device.firmware
            # 多 IMU 摘要也只有 $TLM 才带，$HB 到来时同样继承
            state.imu_count = self.device.imu_count
            state.fuse_mode = self.device.fuse_mode
            state.kf_active = self.device.kf_active
            state.has_tlm = True
        self._emit_state(state)

    def _handle_telemetry(self, line: str) -> None:
        # 字段顺序固定，但按 key 匹配解析：未知 key 忽略、缺 key 保留旧值，
        # 这样固件以后加字段/减字段，上位机都不会崩。
        fields: Dict[str, str] = {}
        for item in line.split(",")[1:]:
            key, sep, value = item.partition("=")
            if not sep:
                continue
            fields[key.strip()] = value.strip()
        if not fields:
            self._log(f"$TLM 无有效字段: {line}")
            return

        now = time.monotonic()
        state = replace(self.device)  # 以现有快照为底，本帧没带的字段保持原值
        state.received_at = now
        state.wall_time = time.time()
        state.frame = "TLM"
        state.has_tlm = True

        # 注意：$TLM 里的 proto 是"遥测帧自己的版本"(2)，而 $HB/$READY 的 proto 是
        # 调参协议版本(1)，两者不是一回事。这里刻意不把 proto 写进 DeviceState，
        # 否则 link.proto 会在 1/2 之间来回跳，旧 GUI 的"proto=1"显示会被破坏。
        if "up" in fields:
            state.uptime_s = _to_int(fields["up"], state.uptime_s)
        if "st" in fields:
            state.state = _to_int(fields["st"], state.state)
        if "arm" in fields:
            state.armed = bool(_to_int(fields["arm"]))
        if "imu" in fields:
            state.imu_ok = bool(_to_int(fields["imu"]))
        if "rc" in fields:
            state.rc_ok = bool(_to_int(fields["rc"]))
        if "thr" in fields:
            state.rc_thr_us = _to_int(fields["thr"], state.rc_thr_us)
        if "rud" in fields:
            state.rc_rud_us = _to_int(fields["rud"], state.rc_rud_us)
        if "othr" in fields:
            state.out_thr_us = _to_int(fields["othr"], state.out_thr_us)
        if "orud" in fields:
            state.out_rud_us = _to_int(fields["orud"], state.out_rud_us)
        # 以下五项设备端是"物理量 × 10"的整数，解析时除以 10 还原
        if "gz" in fields:
            state.yaw_rate_dps = _to_float(fields["gz"]) / 10.0
        if "yaw" in fields:
            state.yaw_deg = _to_float(fields["yaw"]) / 10.0
        if "pid" in fields:
            state.pid_us = _to_int(fields["pid"], state.pid_us)
        if "roll" in fields:
            state.roll_deg = _to_float(fields["roll"]) / 10.0
        if "pit" in fields:
            state.pitch_deg = _to_float(fields["pit"]) / 10.0
        if "sp" in fields:
            state.rate_setpoint_dps = _to_float(fields["sp"]) / 10.0
        if "mode" in fields:
            state.mode = _to_int(fields["mode"], state.mode)
        if "rssi" in fields:
            state.rssi_dbm = _to_int(fields["rssi"], state.rssi_dbm)
        if "tcp" in fields:
            state.tcp_clients = _to_int(fields["tcp"], state.tcp_clients)
        if "ble" in fields:
            state.ble_on = bool(_to_int(fields["ble"]))
        if "heap" in fields:
            state.heap_kb = _to_int(fields["heap"], state.heap_kb)
        if "loop" in fields:
            state.loop_us = _to_int(fields["loop"], state.loop_us)
        if "fw" in fields and fields["fw"]:
            state.firmware = fields["fw"]
        # 多 IMU 摘要：旧固件不带这三个 key，此时 replace() 已经保留了上一帧的值，
        # 所以这里只在 key 存在时覆盖（与上面其它字段同样的"缺 key 保留"语义）。
        if "imus" in fields:
            state.imu_count = _to_int(fields["imus"], state.imu_count)
        if "fuse" in fields:
            state.fuse_mode = _to_int(fields["fuse"], state.fuse_mode)
        if "kf" in fields:
            state.kf_active = bool(_to_int(fields["kf"]))

        self._emit_state(state)
        # $TLM 也是"链路活着"的证据（与 $HB 同等对待）
        self._last_tlm_mono = now

    def _handle_net(self, line: str) -> None:
        # $NET,mode,ip,port,clients,rssi,ble_on,ble_conn,ssid
        # ssid 放最后且不含逗号，所以最多切 8 刀（第 9 段整体是 ssid，允许含空格）
        parts = line.split(",", 8)
        if len(parts) < 9:
            self._log(f"$NET 字段不足: {line}")
            return
        self.net = {
            "mode": parts[1].strip(),
            "ip": parts[2].strip(),
            "port": _to_int(parts[3], DEFAULT_TCP_PORT),
            "clients": _to_int(parts[4]),
            "rssi": _to_int(parts[5]),
            "ble_on": bool(_to_int(parts[6])),
            "ble_conn": bool(_to_int(parts[7])),
            "ssid": parts[8].strip(),
        }

    def _handle_imu(self, line: str) -> None:
        """解析 `$IMU,n=..,nf=..,fuse=..,kf=..,sz=..,s0=<type>:<bus>:<pin>:<ok>,s1=...`。

        容错原则与 `$TLM` 一致：
        * 字段可缺、可乱序，未知 key 直接忽略（固件以后加字段不会让上位机崩）；
        * `sz` 缺省时用实际解析到的槽位数；`n`/`nf` 缺省时按 `ok` 现算；
        * 每个槽位 `type:bus:pin:ok` 里少几段也能接受（缺的段留空/记 0），
          这样某一版固件少打一个字段不会导致整帧被丢掉。

        为什么帧里用 `s<i>=` 的 key 而不是按出现顺序：协议保证 i 从 0 连续不跳号，
        但按 key 取 index 更稳——将来若设备只回变化的槽位，索引也不会错位。
        """
        info: Dict[str, object] = empty_imu()
        # fuse 是"参数"而不是每周期的测量值：帧里没写时沿用上一次的，
        # 避免一帧字段不全就把 GUI 的融合方式显示闪回 0。
        info["fuse"] = _to_int(self.imu.get("fuse"))
        present = set()
        sensors: List[Dict[str, object]] = []

        for item in line.split(",")[1:]:
            key, sep, value = item.partition("=")
            if not sep:
                continue
            key = key.strip().lower()
            value = value.strip()
            if key in ("n", "nf", "fuse", "kf", "sz"):
                info[key] = _to_int(value)
                present.add(key)
                continue
            if len(key) > 1 and key[0] == "s" and key[1:].isdigit():
                sensors.append(_parse_imu_sensor(value, int(key[1:])))

        sensors.sort(key=lambda sensor: int(sensor["index"]))
        info["sensors"] = sensors
        # sz 以"设备说的"为准，但设备没给（或给 0 却有槽位）时用实际条数兜底
        if sensors:
            info["sz"] = max(_to_int(info.get("sz")), len(sensors))
        if "n" not in present:
            info["n"] = sum(1 for sensor in sensors if sensor["ok"])
        if "nf" not in present:
            info["nf"] = sum(1 for sensor in sensors if not sensor["ok"])

        self.imu = info
        self._imu_seq += 1
        # 顺手同步到设备快照（不发状态回调）：`imu add/del` 之后 GUI 的
        # 「IMU 数量 / 融合方式」不用等下一帧 $TLM 就能更新。
        self.device.imu_count = _to_int(info.get("n"))
        self.device.fuse_mode = _to_int(info.get("fuse"))
        self.device.kf_active = bool(_to_int(info.get("kf")))
        detail = ",".join(
            f"s{sensor['index']}={sensor['type']}:{sensor['bus']}:{sensor['pin']}:{sensor['ok']}"
            for sensor in sensors
        ) or "无槽位"
        self._log(
            f"$IMU: {info['n']} 个正常 / {info['nf']} 个失败（槽位 {info['sz']}，"
            f"融合 fuse={info['fuse']} kf={info['kf']}）[{detail}]"
        )

    def _emit_state(self, state: DeviceState) -> None:
        """把新快照登记为当前状态，并刷新 link_ok、通知回调。"""
        self.device = state
        self.proto = state.proto
        if state.frame == "HB":
            self.tuning = state.tuning
        if state.firmware:
            self.firmware = state.firmware
        self._last_hb_mono = state.received_at
        if self._on_state is not None:
            try:
                self._on_state(state)
            except Exception:  # 回调异常不能打断读线程
                pass

    def _log(self, message: str) -> None:
        if self._on_log is not None:
            try:
                self._on_log(message)
            except Exception:
                pass


def _to_int(text: str, default: int = 0) -> int:
    try:
        return int(float(text))
    except (TypeError, ValueError):
        return default


def _to_float(text: str, default: float = 0.0) -> float:
    try:
        return float(text)
    except (TypeError, ValueError):
        return default


def _fmt_value(value) -> str:
    """把数值格式化成设备端 atof 能解析、又不带多余精度的文本。"""
    if isinstance(value, bool):
        return "1" if value else "0"
    if isinstance(value, int):
        return str(value)
    text = f"{float(value):.3f}".rstrip("0").rstrip(".")
    return text or "0"


# ---------------------------------------------------------------------------
# 多 IMU：$IMU 结构、槽位文本、地址/CS 规范化
#
# 这些函数放在模块级而不是类里，是因为 GUI 的列表、CLI 的打印、selftest 的
# 断言都要用同一套格式化/校验规则，三处各写一份迟早会悄悄不一致。
# ---------------------------------------------------------------------------

def empty_imu() -> Dict[str, object]:
    """一帧"空"的 `$IMU` 快照：0 个正常、0 个失败、0 个槽位。

    槽位列表是空 list 而不是 None，调用方可以直接遍历/取 len，不用先判空。
    """
    return {"n": 0, "nf": 0, "fuse": 0, "kf": 0, "sz": 0, "sensors": []}


def _parse_imu_sensor(text: str, index: int) -> Dict[str, object]:
    """解析 `s<i>=<type>:<bus>:<pin>:<ok>` 的值部分（缺段容错）。"""
    parts = text.split(":")
    type_text = (parts[0].strip().lower() if parts else "") or "unknown"
    bus_text = parts[1].strip().lower() if len(parts) > 1 else ""
    pin_text = parts[2].strip() if len(parts) > 2 else ""
    ok = _to_int(parts[3]) if len(parts) > 3 else 0
    return {
        "type": type_text,
        "bus": bus_text,
        "pin": pin_text,
        "ok": 1 if ok else 0,
        "index": int(index),
    }


def imu_sensor_text(index: int, sensor: Dict[str, object]) -> str:
    """把一个传感器槽位格式化成 GUI/CLI 的一行：``0  mpu6500  spi:4  正常``。

    失败显示"失败"、`unknown` 型号显示"未知"——和协议文档里的界面要求一致；
    型号名不再补零对齐（tkinter 列表默认是比例字体，补空格反而更乱）。
    """
    type_key = str(sensor.get("type", "unknown")).lower()
    type_name = IMU_TYPE_NAMES.get(type_key, type_key or "未知")
    bus = str(sensor.get("bus", "") or "?")
    pin = str(sensor.get("pin", "") or "?")
    status = "正常" if _to_int(sensor.get("ok")) else "失败"
    return f"{int(index)}  {type_name}  {bus}:{pin}  {status}"


def normalize_imu_pin(bus: str, pin) -> str:
    """把用户输入的 I2C 地址 / SPI CS 规范化成 **$IMU 回读/界面显示** 的写法。

    * **SPI**：CS 是十进制 GPIO 号（默认 4/13），统一成不带前导零的十进制。
    * **I2C**：`$IMU` 里 pin 是"小写、两位、不带 0x"的十六进制（``68``/``6a``），
      但 `imu add` 协议还接受 ``0x6a`` 和十进制 ``106``。这里统一成 $IMU 的形态，
      保证"输入 → 回读 → 显示"三处一致，不会一会儿 `0x6A`、一会儿 `106`、
      一会儿 `6a`。真正下发命令时 `imu_add()` 会给 I2C 地址补 ``0x`` 前缀，
      因为固件解析器对裸写 "68" 有十进制歧义（详见 `imu_add` 的注释）。

    歧义处理：纯数字串先按十六进制理解（因为 ``68``/``69``/``6a``/``6b`` 是协议
    默认写法）；若解出来的值不是合法 7 位地址（>0x77），再按十进制理解
    （``104``~``107`` 这种写法就是这么来的）。``0x`` 前缀一律按十六进制。
    """
    text = str(pin if pin is not None else "").strip().lower()
    if not text:
        raise ValueError("地址 / CS 不能为空")
    if bus == "spi":
        try:
            value = int(text, 10)
        except ValueError as exc:
            raise ValueError(f"SPI CS 必须是十进制 GPIO 号: {pin!r}") from exc
        if not 0 <= value <= 48:
            raise ValueError(f"SPI CS 超出范围（0~48）: {value}")
        return str(value)

    if bus != "i2c":
        raise ValueError(f"未知总线: {bus!r}")

    value: Optional[int] = None
    if text.startswith("0x"):
        try:
            value = int(text, 16)
        except ValueError as exc:
            raise ValueError(f"I2C 地址不是合法十六进制: {pin!r}") from exc
    else:
        try:
            hex_value = int(text, 16)
        except ValueError as exc:
            raise ValueError(f"I2C 地址无法解析: {pin!r}") from exc
        if 0x08 <= hex_value <= 0x77:
            value = hex_value
        elif text.isdigit() and 0x08 <= int(text, 10) <= 0x77:
            value = int(text, 10)
    if value is None or not (0x08 <= value <= 0x77):
        raise ValueError(f"I2C 地址超出 7 位范围（0x08~0x77）: {pin!r}")
    return f"{value:02x}"


#: 链路类型的中文显示名（GUI/CLI/日志共用）
LINK_KIND_NAMES = {
    "serial": "串口",
    "tcp": "WiFi(TCP)",
    "udp": "UDP(仅监听)",
    "ble": "BLE",
}


def parse_host_port(text: str, default_port: int = DEFAULT_TCP_PORT) -> tuple:
    """把 ``host:port`` / ``host`` / ``[ipv6]:port`` 解析成 (host, port)。

    GUI 的输入框和 CLI 的 ``--tcp`` 都允许用户只写主机名（端口取默认 5765），
    所以这里做一层容错；解析不出来就抛 ValueError，由调用方提示用户。
    """
    text = (text or "").strip()
    if not text:
        raise ValueError("地址不能为空（格式 host:port，例如 192.168.4.1:5765）")
    if text.startswith("["):  # [::1]:5765
        host, _, rest = text[1:].partition("]")
        if not host:
            raise ValueError(f"IPv6 地址格式不正确: {text}")
        if rest.startswith(":") and rest[1:].isdigit():
            return host, int(rest[1:])
        return host, default_port
    if ":" in text:
        host, _, port_text = text.rpartition(":")
        if port_text.isdigit():
            if not host:
                raise ValueError(f"地址格式不正确: {text}")
            port = int(port_text)
            if not (0 < port < 65536):
                raise ValueError(f"端口超出范围: {port}")
            return host, port
    return text, default_port


# ---------------------------------------------------------------------------
# 遥测 CSV 记录
#
# 为什么放在后端：GUI 的「记录遥测」、CLI 的 --csv 和 selftest 都用同一套
# 列定义与格式，避免三处各写一份、字段顺序悄悄不一致。
# 用标准库 csv 写入，Excel/WPS 直接能用；时间戳用本地时间（人看的是本地时间），
# 另外保留 frame 列区分这一行来自 $HB 还是 $TLM。
# ---------------------------------------------------------------------------

CSV_COLUMNS = [
    "timestamp",
    "frame",
    "proto",
    "state",
    "armed",
    "imu_ok",
    "rc_ok",
    "rc_thr_us",
    "rc_rud_us",
    "out_thr_us",
    "out_rud_us",
    "yaw_rate_dps",
    "yaw_deg",
    "pid_us",
    "uptime_s",
    "roll_deg",
    "pitch_deg",
    "rate_setpoint_dps",
    "mode",
    "rssi_dbm",
    "tcp_clients",
    "ble_on",
    "heap_kb",
    "loop_us",
    "firmware",
]


def csv_row(state: DeviceState, frame: Optional[str] = None) -> List[str]:
    """把一帧状态转成 CSV 行（字符串列表），列顺序与 CSV_COLUMNS 一致。"""
    wall = state.wall_time or time.time()
    stamp = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(wall)) + f".{int(wall * 1000) % 1000:03d}"
    return [
        stamp,
        frame or state.frame,
        str(state.proto),
        str(state.state),
        "1" if state.armed else "0",
        "1" if state.imu_ok else "0",
        "1" if state.rc_ok else "0",
        str(state.rc_thr_us),
        str(state.rc_rud_us),
        str(state.out_thr_us),
        str(state.out_rud_us),
        f"{state.yaw_rate_dps:.1f}",
        f"{state.yaw_deg:.1f}",
        str(state.pid_us),
        str(state.uptime_s),
        f"{state.roll_deg:.1f}",
        f"{state.pitch_deg:.1f}",
        f"{state.rate_setpoint_dps:.1f}",
        str(state.mode),
        str(state.rssi_dbm),
        str(state.tcp_clients),
        "1" if state.ble_on else "0",
        str(state.heap_kb),
        str(state.loop_us),
        state.firmware,
    ]


class TelemetryRecorder:
    """把每帧解析结果追加写进 CSV（线程安全的轻量记录器）。

    用法::

        rec = TelemetryRecorder()
        rec.start("telemetry.csv")      # 文件不存在/为空时自动写表头
        rec.write(link.device)
        rec.stop()

    文件已存在时**追加**而不是覆盖，再次点「记录遥测」可以接着写；
    只有文件不存在或为空才补表头，不会出现两行表头。
    """

    def __init__(self) -> None:
        self.path = ""
        self.rows = 0
        self._handle = None
        self._writer = None
        self._lock = threading.Lock()

    @property
    def active(self) -> bool:
        return self._handle is not None

    def start(self, path: str) -> str:
        """开始记录（若已在记录会先停掉旧的）。返回实际路径。"""
        if not path:
            raise ValueError("记录文件路径不能为空")
        self.stop()
        need_header = (not os.path.exists(path)) or os.path.getsize(path) == 0
        # utf-8-sig：Excel 打开中文表头/日志不乱码
        handle = open(path, "a", newline="", encoding="utf-8-sig")
        writer = csv.writer(handle)
        try:
            if need_header:
                writer.writerow(CSV_COLUMNS)
                handle.flush()
        except Exception:
            handle.close()
            raise
        with self._lock:
            self.path = path
            self._handle = handle
            self._writer = writer
            self.rows = 0
        return path

    def write(self, state: DeviceState, frame: Optional[str] = None) -> bool:
        """写一行；未在记录状态时返回 False（调用方不必自己判断）。"""
        with self._lock:
            if self._handle is None or self._writer is None:
                return False
            self._writer.writerow(csv_row(state, frame))
            self._handle.flush()  # 高频帧也落地：崩溃/断电最多丢最后一行
            self.rows += 1
            return True

    def stop(self) -> None:
        with self._lock:
            handle, self._handle = self._handle, None
            self._writer = None
        if handle is not None:
            try:
                handle.close()
            except OSError:
                pass

    def __enter__(self) -> "TelemetryRecorder":
        return self

    def __exit__(self, *_exc) -> None:
        self.stop()


# ---------------------------------------------------------------------------
# 参数表文件（JSON）：保存/写入参数都用它，便于备份、对比、批量下发
# 格式与 STM32 版一致（format 仍是 STM32BoatControl.params），可直接互通。
# ---------------------------------------------------------------------------

def save_params_file(path: str, params: Dict[str, float], device: Optional[Dict] = None) -> Dict:
    """把参数表写成 JSON 文件（人可读、可版本管理、可手工编辑）。

    文件结构::

        {
          "format": "STM32BoatControl.params",
          "version": 1,
          "saved_at": "2026-11-20 22:30:00",
          "device": {"proto": 1, "firmware": "0.3.0"},
          "params": {"kp": 2.5, "ki": 0.8, ...}
        }
    """
    payload = {
        "format": PARAM_FILE_FORMAT,
        "version": PARAM_FILE_VERSION,
        "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "device": dict(device or {}),
        "params": {str(name): float(value) for name, value in sorted(params.items())},
    }
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(payload, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    return payload


def load_params_file(path: str) -> Dict[str, float]:
    """读取参数表文件，返回 {参数名: 数值}；格式不对时抛 ValueError。"""
    try:
        with open(path, "r", encoding="utf-8") as handle:
            payload = json.load(handle)
    except OSError as exc:
        raise ValueError(f"无法读取文件: {exc}") from exc
    except json.JSONDecodeError as exc:
        raise ValueError(f"不是合法的 JSON: {exc}") from exc

    if not isinstance(payload, dict):
        raise ValueError("参数表文件结构不正确")
    if payload.get("format") != PARAM_FILE_FORMAT:
        raise ValueError(f"不是本项目的参数表文件 (format={payload.get('format')!r})")
    if payload.get("version") != PARAM_FILE_VERSION:
        raise ValueError(f"参数表文件版本不支持: {payload.get('version')!r}")

    raw = payload.get("params")
    if not isinstance(raw, dict) or not raw:
        raise ValueError("参数表文件里没有 params")

    params: Dict[str, float] = {}
    for name, value in raw.items():
        try:
            params[str(name)] = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"参数 {name} 的数值不合法: {value!r}") from exc
    return params


__all__ = [
    "BoatLink",
    "DeviceState",
    "LinkError",
    "TelemetryRecorder",
    "TcpTransport",
    "UdpTransport",
    "BleTransport",
    "PROTOCOL_VERSION",
    "HEARTBEAT_INTERVAL",
    "LINK_TIMEOUT",
    "DEFAULT_TCP_PORT",
    "DEFAULT_UDP_PORT",
    "NUS_SERVICE_UUID",
    "NUS_RX_UUID",
    "NUS_TX_UUID",
    "STATE_NAMES",
    "MODE_NAMES",
    "IMU_TYPES",
    "IMU_TYPE_NAMES",
    "IMU_BUSES",
    "FUSE_MODE_NAMES",
    "FUSE_MODE_SHORT",
    "LINK_KIND_NAMES",
    "PARAM_FILE_FORMAT",
    "PARAM_FILE_VERSION",
    "CSV_COLUMNS",
    "csv_row",
    "parse_host_port",
    "save_params_file",
    "load_params_file",
    "empty_imu",
    "imu_sensor_text",
    "normalize_imu_pin",
]
