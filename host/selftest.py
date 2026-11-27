"""
selftest.py — 无硬件自测（串口 mock / TCP / UDP / BLE 缺依赖 / 遥测解析 / CSV / GUI）。

用 mock_device 模拟一块跑着 ESP32 版固件的板子，验证：
  1. 心跳 / 调参模式进入与退出（含心跳超时自动退出）
  2. dump / get / set / 参数限幅 / 模式切换
  3. 台架模式直驱输出 / stop 回安全态
  4. 板载 Flash 掉电保存 / 上电恢复 / 参数表文件导出与写入
  5. `$TLM` 扩展遥测解析（×10 换算、未知 key 忽略）、`$NET` 解析
  6. 新增命令：net / wifi / ble / telem / udpb / tlm，以及 telemhz 参数
  7. TCP 传输：进程内 mock TCP 服务器（127.0.0.1 随机端口）跑完整链路
  8. UDP 只监听：外部发一帧 `$TLM`，验证收到且 send() 返回 False
  9. CSV 记录：表头、行数、追加不重复表头
 10. BLE 缺 bleak 时立即抛 LinkError（不阻塞）
 11. CLI：--monitor 里的 imus=/kf=、--imu 打印、`cli.py --mock --imu` 端到端
 12. GUI 冒烟测试（构建窗口 + 轮询遥测；无法开窗时 SKIP）
 13. GUI 多 IMU 分组：列表行文本、未连接禁用、融合下拉 -> set_param、失败/未知显示

多 IMU 相关（协议见 docs/IMU_PROTOCOL.md）：
  * `$IMU` 解析：0/1/2 个槽位、ok=0 失败项、unknown 型号、缺字段容错；
  * `imu add/del/auto/scan/info` 的应答与 self.imu 刷新（$IMU 不混进 response）；
  * `$TLM` 新 key imus/fuse/kf 与旧字段兼容、缺 key 保留旧值；
  * 融合参数 fuse/kfqa/kfqb/kfr（总数 37，含范围限幅回读）；
  * mock `--imu-multi` 的 n=2/kf=1 与 $TLM 摘要。

运行::

    python host/selftest.py

退出码 0 表示全部通过（SKIP 不算失败）。
"""

from __future__ import annotations

import csv
import os
import socket
import sys
import tempfile
import threading
import time
import traceback

from boatlink import (
    CSV_COLUMNS,
    BoatLink,
    DeviceState,
    LinkError,
    STATE_NAMES,
    TelemetryRecorder,
    imu_sensor_text,
    load_params_file,
)
from mock_device import PARAMS, MockFlash, MockSerial, MockTcpServer

_passed: list[str] = []
_failed: list[str] = []


def check(name: str, condition: bool, detail: str = "") -> None:
    if condition:
        _passed.append(name)
        print(f"PASS  {name}" + (f"  [{detail}]" if detail else ""))
    else:
        _failed.append(name)
        print(f"FAIL  {name}" + (f"  [{detail}]" if detail else ""))


def wait_for(predicate, timeout: float = 2.0, step: float = 0.01) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(step)
    return False


class FeedTransport:
    """测试用传输对象：把预先排好的行喂给 BoatLink 的读线程。

    用它就能在没有设备、没有 socket 的情况下精确构造任意 `$HB` / `$TLM` / `$NET`，
    验证"协议解析"这一层，而不是"能不能连上"这一层（后者由 TCP/UDP 用例覆盖）。
    """

    def __init__(self) -> None:
        self._lines: list[bytes] = []
        self._lock = threading.Lock()
        self.closed = False

    def feed(self, line: str) -> None:
        with self._lock:
            self._lines.append((line + "\r\n").encode("ascii", errors="replace"))

    def write(self, data: bytes) -> int:  # noqa: ARG002 - 测试里不关心上位机发什么
        return len(data)

    def readline(self) -> bytes:
        deadline = time.monotonic() + 0.02
        while True:
            with self._lock:
                if self._lines:
                    return self._lines.pop(0)
            if time.monotonic() >= deadline:
                return b""
            time.sleep(0.002)

    def in_waiting(self) -> int:
        with self._lock:
            return sum(len(line) for line in self._lines)

    def close(self) -> None:
        self.closed = True


# ---------------------------------------------------------------------------
# 1~4：原有自测（协议 / 调参生命周期 / Flash / 参数表文件）
# ---------------------------------------------------------------------------

def test_protocol() -> None:
    print("\n== 协议 / 调参模式 / 参数读写 ==")
    mock = MockSerial()
    logs: list[str] = []
    link = BoatLink(on_log=logs.append, heartbeat_interval=0.1)
    link.connect(transport=mock)

    entered = wait_for(lambda: link.link_ok and link.tuning, 2.0)
    check("心跳应答并进入调参模式", entered, f"tuning={link.tuning} proto={link.proto}")
    check("握手信息(固件/参数个数)", link.proto == 1 and link.param_count == len(PARAMS),
          f"proto={link.proto} params={link.param_count}")
    check("心跳状态字段解析", link.device.state in STATE_NAMES and link.device.rc_thr_us == 1000,
          f"state={link.device.state_name} rc_thr={link.device.rc_thr_us}")

    params = link.dump_params()
    check("dump 参数数量", len(params) == len(PARAMS), f"{len(params)}/{len(PARAMS)}")
    check("dump 默认值 kp=2.5", abs(params.get("kp", 0.0) - 2.5) < 1e-6, f"{params.get('kp')}")
    check("dump 默认值 mode=0(单环角速度阻尼)", abs(params.get("mode", -1) - 0) < 1e-6,
          f"{params.get('mode')}")
    check("dump 默认值 rudinv=0(不反转)", abs(params.get("rudinv", -1) - 0) < 1e-6,
          f"{params.get('rudinv')}")

    link.set_param("rudinv", 1)
    check("舵机反转参数可设置(rudinv=1)", abs(link.get_param("rudinv") - 1.0) < 1e-6)
    link.set_param("rudinv", 0)

    check("PID 积分限幅参数存在", all(name in params for name in ("kimin", "kimax", "akimin", "akimax")))
    check("内环微分低通默认 20Hz", abs(params.get("klpf", 0.0) - 20.0) < 1e-6,
          f"{params.get('klpf')}")
    check("外环微分低通默认 10Hz", abs(params.get("aklpf", 0.0) - 10.0) < 1e-6,
          f"{params.get('aklpf')}")
    check("内环积分限幅默认 ±500us",
          abs(params.get("kimin", 0.0) + 500.0) < 1e-6 and abs(params.get("kimax", 0.0) - 500.0) < 1e-6,
          f"{params.get('kimin')}/{params.get('kimax')}")
    check("IMU 低通默认 30Hz", abs(params.get("imulpf", 0.0) - 30.0) < 1e-6,
          f"{params.get('imulpf')}")
    check("IMU 陀螺死区默认 0.05", abs(params.get("imudz", 0.0) - 0.05) < 1e-6,
          f"{params.get('imudz')}")
    link.set_param("imulpf", 50)
    check("IMU 低通参数可修改(50Hz)", abs(link.get_param("imulpf") - 50.0) < 1e-6)
    link.set_param("imulpf", 30)

    actual = link.set_param("kp", 3.5)
    check("set kp 立即生效", abs(actual - 3.5) < 1e-6 and abs(link.get_param("kp") - 3.5) < 1e-6)
    clamped = link.set_param("kp", 999)
    check("参数按范围限幅(kp 上限 50)", abs(clamped - 50.0) < 1e-6, f"{clamped}")

    link.set_mode("cascade")
    check("模式切换 cascade", abs(link.get_param("mode") - 1.0) < 1e-6)
    link.set_mode("single")
    check("模式切换 single", abs(link.get_param("mode") - 0.0) < 1e-6)

    lines = link.request("bogus_command_xyz", timeout=1.0)
    check("未知命令返回 ERR", any(line.startswith("ERR") for line in lines), lines[-1] if lines else "")

    link.bench(True)
    check("bench on 进入台架态", mock.state == 4, f"state={mock.state}")
    link.drive(throttle_us=1400, rudder_us=1600)
    time.sleep(0.08)
    check("台架直驱输出 thr=1400 rud=1600", mock.out_thr == 1400 and mock.out_rud == 1600,
          f"{mock.out_thr}/{mock.out_rud}")
    link.stop()
    check("stop 回安全态", mock.state == 1 and mock.armed == 0 and mock.out_thr == 1000,
          f"state={mock.state} out_thr={mock.out_thr}")

    link.disconnect()
    check("断开后客户端标记为未连接", not link.connected and not link.tuning)
    check("断开后 link_ok 立即变 False", not link.link_ok)


def test_tuning_lifecycle() -> None:
    print("\n== 调参模式进入/退出/心跳超时 ==")
    mock = MockSerial()
    link = BoatLink(heartbeat_interval=30.0)  # 关掉自动心跳，手动控制时序
    link.connect(transport=mock)

    link.heartbeat()
    check("手动心跳可进入调参模式", wait_for(lambda: link.tuning and link.link_ok, 1.0))

    link.leave_tuning()
    check("bye 主动退出调参模式", wait_for(lambda: not link.tuning, 1.0))

    # 不再发心跳，等设备端 1s 超时逻辑
    timed_out = wait_for(lambda: not mock.tuning, 2.0)
    check("设备端心跳超时自动退出调参模式", timed_out, "mock 模拟的固件 1s 超时")

    link.heartbeat()
    check("再次心跳可重新进入调参模式", wait_for(lambda: link.tuning, 1.0))
    link.disconnect()


def test_flash_and_param_file() -> None:
    print("\n== 板载 Flash 掉电保存 / 参数表文件 ==")
    flash = MockFlash()
    link = BoatLink(heartbeat_interval=0.1)
    link.connect(transport=MockSerial(flash=flash))
    wait_for(lambda: link.link_ok and link.tuning, 2.0)
    check("进入调参模式(Flash 测试)", link.tuning)

    params = link.dump_params()
    check("参数表包含 autosave 项", "autosave" in params, f"共 {len(params)} 项")
    check("默认 autosave=1", abs(params.get("autosave", 0) - 1.0) < 1e-6)

    link.set_param("kp", 4.25)
    link.set_param("mode", 0)
    link.save_flash()
    info = link.flash_info()
    check("save 命令写入板载 Flash", info.get("stored") == 1 and info.get("saves", 0) >= 1,
          f"stored={info.get('stored')} saves={info.get('saves')}")
    link.disconnect()

    # 模拟断电重启：同一块 Flash -> 新设备实例
    link2 = BoatLink(heartbeat_interval=0.1)
    link2.connect(transport=MockSerial(flash=flash))
    wait_for(lambda: link2.link_ok and link2.tuning, 2.0)
    reboot = link2.dump_params()
    check("重启后参数从 Flash 恢复(kp=4.25)", abs(reboot.get("kp", 0) - 4.25) < 1e-6,
          f"kp={reboot.get('kp')}")
    check("重启后模式也恢复(mode=0)", abs(reboot.get("mode", -1) - 0) < 1e-6,
          f"mode={reboot.get('mode')}")
    check("重启后 flash 状态为已载入", link2.flash_info().get("loaded") == 1)

    # 参数表文件：导出 -> 改参数 -> 从文件写回
    tmp_path = os.path.join(tempfile.gettempdir(), "boat_params_selftest.json")
    try:
        saved = link2.save_params_to_file(tmp_path)
        check("参数表文件导出", os.path.isfile(tmp_path) and len(saved) == len(PARAMS),
              f"{tmp_path}")
        loaded = load_params_file(tmp_path)
        check("参数表文件可读回", abs(loaded.get("kp", 0) - 4.25) < 1e-6,
              f"kp={loaded.get('kp')}")

        link2.set_param("kp", 1.0)
        applied, skipped = link2.apply_params_from_file(tmp_path)
        check("从参数表文件写入设备", len(applied) == len(saved) and not skipped,
              f"applied={len(applied)} skipped={skipped}")
        check("文件写入后设备参数一致", abs(link2.get_param("kp") - 4.25) < 1e-6)
    finally:
        link2.disconnect()
        if os.path.exists(tmp_path):
            os.remove(tmp_path)


# ---------------------------------------------------------------------------
# 5：$TLM / $NET 解析（纯解析层，用 FeedTransport 精确构造帧）
# ---------------------------------------------------------------------------

def test_tlm_parsing() -> None:
    print("\n== $TLM / $NET 解析 ==")
    feed = FeedTransport()
    # 关掉自动心跳：这样 link_ok 只可能由"收到帧"刷新，能证明 $TLM 也续命
    link = BoatLink(heartbeat_interval=30.0)
    link.connect(transport=feed)

    # 先只给一帧 $HB：旧字段应正常解析，扩展字段应保持"没有"
    feed.feed("$HB,1,1,1,0,1,1,1000,1500,1000,1500,0,0,0,5")
    got_hb = wait_for(lambda: link.device.received_at > 0, 1.0)
    check("只收到 $HB 时 has_tlm=False", got_hb and not link.device.has_tlm,
          f"has_tlm={link.device.has_tlm}")
    check("$HB 15 字段解析不变", link.device.rc_thr_us == 1000 and link.device.out_rud_us == 1500
          and link.device.uptime_s == 5, f"uptime={link.device.uptime_s}")

    # $TLM：包含全部字段 + 一个未知 key（zzz=99，必须被忽略而不是报错）
    feed.feed(
        "$TLM,proto=2,up=123,st=2,arm=1,imu=1,rc=1,thr=1520,rud=1480,othr=1600,orud=1450,"
        "gz=-123,yaw=456,pid=-78,roll=123,pit=-45,sp=250,mode=1,rssi=-63,tcp=2,ble=1,"
        "heap=142,loop=4000,fw=0.4.0,zzz=99"
    )
    got_tlm = wait_for(lambda: link.device.has_tlm, 1.0)
    state = link.device
    check("$TLM 到达并标记 has_tlm", got_tlm)
    check("$TLM 也刷新链路活性(link_ok)", link.link_ok,
          "关掉了自动心跳，link_ok 只能由帧刷新")
    check("$TLM 角速度/航向 ×10 换算", abs(state.yaw_rate_dps + 12.3) < 1e-6
          and abs(state.yaw_deg - 45.6) < 1e-6, f"gz={state.yaw_rate_dps} yaw={state.yaw_deg}")
    check("$TLM roll/pitch ×10 换算", abs(state.roll_deg - 12.3) < 1e-6
          and abs(state.pitch_deg + 4.5) < 1e-6, f"roll={state.roll_deg} pitch={state.pitch_deg}")
    check("$TLM 目标角速度 sp ×10 换算", abs(state.rate_setpoint_dps - 25.0) < 1e-6,
          f"sp={state.rate_setpoint_dps}")
    check("$TLM 微秒/整型字段", state.rc_thr_us == 1520 and state.rc_rud_us == 1480
          and state.out_thr_us == 1600 and state.out_rud_us == 1450
          and state.pid_us == -78 and state.uptime_s == 123 and state.state == 2
          and state.armed,
          f"thr={state.rc_thr_us} othr={state.out_thr_us} pid={state.pid_us}")
    check("$TLM 网络/资源字段", state.rssi_dbm == -63 and state.tcp_clients == 2
          and state.ble_on and state.heap_kb == 142 and state.loop_us == 4000,
          f"rssi={state.rssi_dbm} heap={state.heap_kb} loop={state.loop_us}")
    check("$TLM 控制模式/固件版本", state.mode == 1 and state.firmware == "0.4.0",
          f"mode={state.mode} fw={state.firmware}")
    check("$TLM 未知 key 被忽略", not hasattr(state, "zzz") and state.loop_us == 4000)

    # 缺 key 的帧：没带的字段保留旧值（设备以后增减字段也不会把界面清空）
    feed.feed("$TLM,up=124,roll=-456")
    kept = wait_for(lambda: link.device.uptime_s == 124 and abs(link.device.roll_deg + 45.6) < 1e-6, 1.0)
    check("$TLM 缺 key 时保留旧值", kept and abs(link.device.pitch_deg + 4.5) < 1e-6,
          f"up={link.device.uptime_s} roll={link.device.roll_deg} pitch={link.device.pitch_deg}")

    # 多 IMU 摘要：$TLM 末尾追加 imus/fuse/kf（只做新增，旧字段一个都不改）
    feed.feed("$TLM,up=125,thr=1500,loop=4100,imus=2,fuse=2,kf=1")
    got_imu_tlm = wait_for(lambda: link.device.imu_count == 2, 1.0)
    state = link.device
    check("$TLM 解析 imus/fuse/kf",
          got_imu_tlm and state.fuse_mode == 2 and state.kf_active is True,
          f"imus={state.imu_count} fuse={state.fuse_mode} kf={state.kf_active}")
    check("$TLM 新增 key 不影响旧字段",
          state.rc_thr_us == 1500 and state.loop_us == 4100 and state.pid_us == -78
          and abs(state.pitch_deg + 4.5) < 1e-6,
          f"thr={state.rc_thr_us} loop={state.loop_us} pid={state.pid_us}")
    feed.feed("$TLM,up=126")
    kept_imu = wait_for(lambda: link.device.uptime_s == 126, 1.0)
    check("$TLM 缺 imus/fuse/kf 时保留旧值",
          kept_imu and link.device.imu_count == 2 and link.device.fuse_mode == 2
          and link.device.kf_active is True,
          f"imus={link.device.imu_count} fuse={link.device.fuse_mode} kf={link.device.kf_active}")

    # $NET：8 个字段，ssid 在最后（这里故意带一个 '-'，验证不被顺手切坏）
    feed.feed("$NET,ap,192.168.4.1,5765,2,-61,1,1,ESP32Boat-Control")
    got_net = wait_for(lambda: bool(link.net), 1.0)
    net = link.net
    check("$NET 解析", got_net and net.get("mode") == "ap" and net.get("ip") == "192.168.4.1"
          and net.get("port") == 5765 and net.get("clients") == 2
          and net.get("rssi") == -61 and net.get("ble_on") is True
          and net.get("ble_conn") is True and net.get("ssid") == "ESP32Boat-Control",
          str(net))
    link.disconnect()


# ---------------------------------------------------------------------------
# 6：新增命令（net/wifi/ble/telem/udpb/tlm）+ telemhz 参数
# ---------------------------------------------------------------------------

def test_extended_commands() -> None:
    print("\n== 新增命令 net / wifi / ble / telem / udpb / tlm ==")
    mock = MockSerial()
    link = BoatLink(heartbeat_interval=0.1)
    link.connect(transport=mock)
    wait_for(lambda: link.link_ok and link.tuning, 2.0)

    params = link.dump_params()
    check("telemhz 参数出现在 dump 里", abs(params.get("telemhz", -1) - 20.0) < 1e-6,
          f"telemhz={params.get('telemhz')}")
    check("串口链路也有 $TLM 主动推送", wait_for(lambda: link.device.has_tlm, 2.0),
          f"loop={link.device.loop_us}us heap={link.device.heap_kb}KB")

    info = link.net_info()
    check("net_info 字段齐全",
          set(info) == {"mode", "ip", "port", "clients", "rssi", "ble_on", "ble_conn", "ssid"}
          and info["mode"] == "ap" and info["port"] == 5765 and info["ssid"],
          str(info))

    link.set_wifi("MyBoat", "secret123")
    after = link.net_info()
    check("set_wifi 保存并切到 STA", mock.wifi_ssid == "MyBoat" and after.get("mode") == "sta"
          and after.get("ssid") == "MyBoat", str(after))

    link.wifi_enable(False)
    off = link.net_info()
    check("wifi off 后模式 off / rssi=0", off.get("mode") == "off" and off.get("rssi") == 0,
          str(off))
    link.wifi_enable(True)
    check("wifi on 可重新开启", link.net_info().get("mode") in ("ap", "sta"))

    link.ble_enable(False)
    check("ble off", link.net_info().get("ble_on") is False)
    link.ble_enable(True)
    check("ble on", link.net_info().get("ble_on") is True)

    hz = link.set_telemetry(5)
    check("telem 5Hz 下发", hz == 5 and abs(link.get_param("telemhz") - 5.0) < 1e-6,
          f"telemhz={link.get_param('telemhz')}")
    hz_off = link.set_telemetry(0)
    check("telem 0=关闭推送", hz_off == 0 and abs(link.get_param("telemhz") - 0.0) < 1e-6,
          f"telemhz={link.get_param('telemhz')}")
    link.set_telemetry(20)

    link.set_udp_broadcast(True)
    check("udpb on", mock.udp_broadcast == 1)
    link.set_udp_broadcast(False)
    check("udpb off", mock.udp_broadcast == 0)

    state = link.get_tlm()
    check("get_tlm 立即取到一帧 $TLM",
          state.has_tlm and state.loop_us > 0 and state.heap_kb > 0,
          f"loop={state.loop_us}us heap={state.heap_kb}KB rssi={state.rssi_dbm}dBm")

    link.disconnect()


# ---------------------------------------------------------------------------
# 6.1：$IMU 帧解析（纯解析层，0/1/2 个槽位、失败项、unknown、缺字段）
# ---------------------------------------------------------------------------

def test_imu_parsing() -> None:
    print("\n== $IMU 帧解析（0/1/2 个槽位、失败项、unknown、缺字段容错）==")
    feed = FeedTransport()
    # 关掉自动心跳：只有真的收到 $IMU 才会刷新 link.imu
    link = BoatLink(heartbeat_interval=30.0)
    link.connect(transport=feed)

    # 0 个传感器：只有 sz=0，不应该崩，也不应该留下旧槽位
    feed.feed("$IMU,n=0,nf=0,fuse=1,kf=0,sz=0")
    got0 = wait_for(lambda: link._imu_seq >= 1, 1.0)
    check("$IMU sz=0（0 个传感器）", got0 and link.imu["sz"] == 0
          and link.imu["sensors"] == [] and link.imu["n"] == 0,
          f"sz={link.imu['sz']} n={link.imu['n']} sensors={link.imu['sensors']}")

    # 1 个传感器：字段逐个核对
    feed.feed("$IMU,n=1,nf=0,fuse=1,kf=0,sz=1,s0=mpu6050:i2c:68:1")
    got1 = wait_for(lambda: link._imu_seq >= 2, 1.0)
    sensor = link.imu["sensors"][0] if link.imu["sensors"] else {}
    check("$IMU 单传感器字段",
          got1 and link.imu["n"] == 1 and link.imu["sz"] == 1
          and sensor.get("type") == "mpu6050" and sensor.get("bus") == "i2c"
          and sensor.get("pin") == "68" and sensor.get("ok") == 1
          and sensor.get("index") == 0,
          str(link.imu))

    # 2 个传感器，其中第二个读失败（ok=0）
    feed.feed("$IMU,n=1,nf=1,fuse=1,kf=0,sz=2,"
              "s0=mpu6500:spi:4:1,s1=lsm6ds3trc:i2c:6a:0")
    got2 = wait_for(lambda: link._imu_seq >= 3, 1.0)
    two = link.imu
    check("$IMU 双传感器 n/nf/sz",
          got2 and two["n"] == 1 and two["nf"] == 1 and two["sz"] == 2
          and len(two["sensors"]) == 2,
          f"n={two['n']} nf={two['nf']} sz={two['sz']}")
    check("$IMU 失败槽位 ok=0 保留、SPI CS 是十进制",
          len(two["sensors"]) == 2 and two["sensors"][1]["ok"] == 0
          and two["sensors"][1]["type"] == "lsm6ds3trc"
          and two["sensors"][0]["bus"] == "spi" and two["sensors"][0]["pin"] == "4",
          str(two["sensors"]))

    # unknown 型号（探测不到 WHO_AM_I 时固件就是这么报的）要原样保留，界面显示"未知"
    feed.feed("$IMU,n=1,nf=0,fuse=2,kf=1,sz=1,s0=unknown:spi:13:1")
    got_unknown = wait_for(lambda: link._imu_seq >= 4, 1.0)
    text = imu_sensor_text(0, link.imu["sensors"][0]) if link.imu["sensors"] else ""
    check("$IMU unknown 型号保留且显示未知",
          got_unknown and link.imu["sensors"][0]["type"] == "unknown"
          and "未知" in text and "spi:13" in text and "正常" in text,
          text)

    # 缺 n/nf：按 ok 现算；fuse 缺省沿用上一帧（它是参数，不该因为一帧没带就闪回 0）
    feed.feed("$IMU,sz=2,s0=mpu6050:i2c:68:1,s1=mpu6050:i2c:69:1")
    got_missing = wait_for(lambda: link._imu_seq >= 5, 1.0)
    check("$IMU 缺 n/nf 时按 ok 推导、fuse 沿用",
          got_missing and link.imu["n"] == 2 and link.imu["nf"] == 0
          and link.imu["fuse"] == 2,
          f"n={link.imu['n']} nf={link.imu['nf']} fuse={link.imu['fuse']}")

    # 槽位缺 ok 段：容错成失败（ok=0），而不是整帧丢弃
    feed.feed("$IMU,n=1,sz=1,s0=mpu6050:i2c:68")
    got_short = wait_for(lambda: link._imu_seq >= 6, 1.0)
    check("$IMU 槽位缺 ok 段容错",
          got_short and link.imu["sensors"][0]["ok"] == 0
          and link.imu["sensors"][0]["type"] == "mpu6050",
          str(link.imu["sensors"]))
    link.disconnect()


# ---------------------------------------------------------------------------
# 6.2：imu add/del/auto/scan/info 命令应答与 self.imu 刷新
# ---------------------------------------------------------------------------

def test_imu_commands() -> None:
    print("\n== imu / imu scan / imu auto / imu add / imu del / imu info ==")
    mock = MockSerial()
    logs: list[str] = []
    link = BoatLink(on_log=logs.append, heartbeat_interval=0.1)
    link.connect(transport=mock)
    wait_for(lambda: link.link_ok and link.tuning, 2.0)

    # 请求本身只应收到 OK 行：$IMU 帧必须被 _dispatch 吃掉，不混进 response
    lines = link.request("imu", timeout=2.0)
    check("imu 应答是 OK 行且 $IMU 不混入 response",
          any(text.startswith("OK imu") for text in lines)
          and not any(text.startswith("$IMU") for text in lines),
          str(lines))
    info = link.imu_snapshot()
    check("imu 默认模拟 1 个 mpu6050/i2c/68",
          info["n"] == 1 and info["nf"] == 0 and info["sz"] == 1
          and info["sensors"][0]["type"] == "mpu6050"
          and info["sensors"][0]["bus"] == "i2c"
          and info["sensors"][0]["pin"] == "68"
          and info["sensors"][0]["ok"] == 1,
          str(info))

    added = link.imu_add("i2c", "0x6a", "lsm6ds3trc")
    check("imu add i2c 0x6a 生效且地址规范化为 6a",
          added["sz"] == 2 and added["sensors"][1]["bus"] == "i2c"
          and added["sensors"][1]["pin"] == "6a"
          and added["sensors"][1]["type"] == "lsm6ds3trc",
          str(added["sensors"]))
    check("imu add 的 I2C 地址带 0x 前缀下发（规避固件把 68 当十进制的歧义）",
          any("imu add i2c 0x6a lsm6ds3trc" in text for text in logs),
          str([text for text in logs if "imu add" in text]))
    check("imu add 后 n=2 / kf=1（fuse=1 自动模式）",
          added["n"] == 2 and added["kf"] == 1,
          f"n={added['n']} kf={added['kf']} fuse={added['fuse']}")

    scanned = link.imu_scan()
    check("imu scan 应答并刷新状态", scanned["sz"] == 2 and scanned["n"] == 2,
          f"sz={scanned['sz']} n={scanned['n']}")

    detail = link.imu_detail(1)
    check("imu info 返回人读文本", "OK imu[1]" in detail and "lsm6ds3trc" in detail,
          detail)

    removed = link.imu_del(1)
    check("imu del 删除第 2 个传感器", removed["sz"] == 1 and removed["kf"] == 0
          and removed["sensors"][0]["type"] == "mpu6050",
          f"sz={removed['sz']} n={removed['n']} kf={removed['kf']}")

    refused = False
    message = ""
    try:
        link.imu_del(5)
    except LinkError as exc:
        refused = "index out of range" in str(exc)
        message = str(exc)
    check("imu del 索引越界返回 ERR imu: index out of range", refused, message)

    auto = link.imu_auto()
    check("imu auto 清除手工配置、回到自动探测",
          auto["sz"] == 1 and auto["sensors"][0]["type"] == "mpu6050"
          and auto["n"] == 1 and auto["kf"] == 0,
          str(auto))

    spi = link.imu_add("spi", 13, "mpu6500")
    check("imu add spi 13 生效（CS 十进制）",
          spi["sz"] == 2 and spi["sensors"][1]["bus"] == "spi"
          and spi["sensors"][1]["pin"] == "13"
          and spi["sensors"][1]["type"] == "mpu6500",
          str(spi["sensors"]))

    # 参数/型号在本地就校验掉，不用等设备回 ERR
    for bus, pin, imu_type, label in (
        ("i2c", "68", "bogus", "不支持的型号"),
        ("uart", "68", "mpu6050", "不支持的总线"),
        ("i2c", "0x04", "mpu6050", "非法 I2C 地址"),
    ):
        raised = False
        try:
            link.imu_add(bus, pin, imu_type)
        except ValueError:
            raised = True
        check(f"imu add {label} 在本地被拒", raised, f"{bus} {pin} {imu_type}")

    link.disconnect()


# ---------------------------------------------------------------------------
# 6.3：融合参数 fuse / kfqa / kfqb / kfr（总数 37，含范围限幅回读）
# ---------------------------------------------------------------------------

def test_imu_params() -> None:
    print("\n== 融合参数 fuse / kfqa / kfqb / kfr（参数总数 37）==")
    mock = MockSerial()
    link = BoatLink(heartbeat_interval=0.1)
    link.connect(transport=mock)
    wait_for(lambda: link.link_ok and link.tuning, 2.0)

    params = link.dump_params()
    check("参数总数 37（33 + 4）",
          len(PARAMS) == 37 and len(params) == 37 and link.param_count == 37,
          f"PARAMS={len(PARAMS)} dump={len(params)} READY={link.param_count}")
    check("dump 含 fuse/kfqa/kfqb/kfr 默认值",
          abs(params.get("fuse", -1) - 1) < 1e-6
          and abs(params.get("kfqa", 0) - 3.0) < 1e-6
          and abs(params.get("kfqb", 0) - 10.0) < 1e-6
          and abs(params.get("kfr", 0) - 80.0) < 1e-6,
          f"fuse={params.get('fuse')} kfqa={params.get('kfqa')} "
          f"kfqb={params.get('kfqb')} kfr={params.get('kfr')}")

    actual = link.set_param("fuse", 2)
    check("set fuse=2 立即生效", abs(actual - 2.0) < 1e-6
          and abs(link.get_param("fuse") - 2.0) < 1e-6, f"{actual}")
    clamped = link.set_param("fuse", 9)
    check("fuse 上限限幅到 2", abs(clamped - 2.0) < 1e-6, f"{clamped}")
    low = link.set_param("kfr", 0.05)
    check("kfr 下限限幅到 0.1", abs(low - 0.1) < 1e-6, f"{low}")
    high = link.set_param("kfqa", 12.5)
    check("kfqa 可写并回读", abs(high - 12.5) < 1e-6
          and abs(link.get_param("kfqa") - 12.5) < 1e-6, f"{high}")
    qb = link.set_param("kfqb", 25)
    check("kfqb 可写并回读", abs(qb - 25.0) < 1e-6
          and abs(link.get_param("kfqb") - 25.0) < 1e-6, f"{qb}")

    # fuse=2 强制卡尔曼：单个传感器时 $IMU 的 kf 也应为 1
    forced = link.imu_info()
    check("fuse=2 时单传感器 kf=1（强制卡尔曼）",
          forced["kf"] == 1 and forced["n"] == 1,
          f"n={forced['n']} kf={forced['kf']}")
    link.set_param("fuse", 1)
    link.set_param("kfr", 80)
    link.disconnect()


# ---------------------------------------------------------------------------
# 6.4：mock --imu-multi（2 个传感器、$TLM imus=2/kf=1）
# ---------------------------------------------------------------------------

def test_mock_imu_multi() -> None:
    print("\n== 模拟设备 --imu-multi（多传感器 / 自动卡尔曼）==")
    mock = MockSerial(imu_multi=True)
    link = BoatLink(heartbeat_interval=0.1)
    link.connect(transport=mock)
    wait_for(lambda: link.link_ok and link.tuning, 2.0)

    info = link.imu_info()
    check("--imu-multi 模拟 2 个传感器", info["n"] == 2 and info["sz"] == 2, str(info))
    check("--imu-multi 自动模式 kf=1", info["kf"] == 1 and info["fuse"] == 1,
          f"fuse={info['fuse']} kf={info['kf']}")
    check("--imu-multi 传感器型号/总线",
          [(sensor["type"], sensor["bus"], sensor["pin"]) for sensor in info["sensors"]]
          == [("mpu6500", "spi", "4"), ("lsm6ds3trc", "i2c", "6a")],
          str(info["sensors"]))
    got_tlm = wait_for(lambda: link.device.imu_count == 2 and link.device.kf_active, 2.0)
    check("--imu-multi 的 $TLM 带 imus=2 / kf=1", got_tlm,
          f"imus={link.device.imu_count} fuse={link.device.fuse_mode} "
          f"kf={link.device.kf_active}")
    link.disconnect()


# ---------------------------------------------------------------------------
# 7：TCP 传输（进程内 mock TCP 服务器，随机端口）
# ---------------------------------------------------------------------------

def test_tcp_link() -> None:
    print("\n== TCP 传输（mock TCP 服务器，127.0.0.1 随机端口）==")
    server = MockTcpServer(port=0)
    link = BoatLink(heartbeat_interval=0.1)
    try:
        port = server.start()
        link.connect_tcp("127.0.0.1", port, timeout=2.0)
        check("TCP 链路类型记录为 tcp", link.link_kind == "tcp", f"kind={link.link_kind}")
        check("TCP 心跳可进入调参模式", wait_for(lambda: link.link_ok and link.tuning, 3.0),
              f"tuning={link.tuning}")

        hello = link.hello()
        check("TCP hello 握手", hello["proto"] == 1 and hello["params"] == len(PARAMS), str(hello))

        params = link.dump_params()
        check("TCP dump 参数数量", len(params) == len(PARAMS), f"{len(params)}/{len(PARAMS)}")
        check("TCP 链路 dump 含 telemhz", abs(params.get("telemhz", -1) - 20.0) < 1e-6)

        actual = link.set_param("kp", 3.25)
        check("TCP set 参数生效", abs(actual - 3.25) < 1e-6 and abs(link.get_param("kp") - 3.25) < 1e-6)

        check("TCP 收到主动推送的 $TLM",
              wait_for(lambda: link.device.has_tlm and link.device.loop_us > 0, 3.0),
              f"loop={link.device.loop_us}us heap={link.device.heap_kb}KB")

        net = link.net_info()
        check("TCP $NET 解析", net.get("mode") == "ap" and bool(net.get("ssid")), str(net))

        # 设备掉线：服务器关闭客户端 socket -> 读线程应把链路标记为断开
        server.stop()
        check("设备掉线后 link_ok 变 False", wait_for(lambda: not link.link_ok, 3.0))
        check("设备掉线后 connected 变 False", wait_for(lambda: not link.connected, 2.0))
    finally:
        server.stop()
        link.disconnect()
    check("TCP disconnect 后 connected=False", not link.connected)


# ---------------------------------------------------------------------------
# 8：UDP 只监听（外部发一帧 $TLM，验证收到且不能发送）
# ---------------------------------------------------------------------------

def test_udp_link() -> None:
    print("\n== UDP 只监听（只收不发）==")
    # 先占一个空闲端口再释放：UDP 没有 TCP 那种"服务器自己报端口"的用法，
    # 但 connect_udp 绑定后 transport.port 就是真实端口，这里用预留法足够稳。
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()

    link = BoatLink(heartbeat_interval=30.0)  # UDP 本来就不会心跳
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        link.connect_udp(port, "127.0.0.1")
        check("UDP 链路类型/只读标记", link.link_kind == "udp" and link.readonly,
              f"kind={link.link_kind} readonly={link.readonly}")

        frame = (
            "$TLM,proto=2,up=9,st=1,arm=0,imu=1,rc=1,thr=1000,rud=1500,othr=1200,orud=1600,"
            "gz=55,yaw=-90,pid=12,roll=-33,pit=21,sp=-12,mode=0,rssi=-70,tcp=0,ble=0,"
            "heap=99,loop=5000,fw=0.4.1\r\n"
        )
        sender.sendto(frame.encode("ascii"), ("127.0.0.1", port))
        got = wait_for(lambda: link.device.has_tlm, 2.0)
        check("UDP 收到并解析 $TLM", got and abs(link.device.roll_deg + 3.3) < 1e-6
              and abs(link.device.pitch_deg - 2.1) < 1e-6 and link.device.loop_us == 5000,
              f"roll={link.device.roll_deg} pit={link.device.pitch_deg} loop={link.device.loop_us}")
        check("UDP 链路 link_ok 由遥测刷新", link.link_ok)

        sent = link.send("hb")
        check("UDP 下 send() 返回 False（不伪造成功）", sent is False)
        refused = False
        try:
            link.request("hb")
        except LinkError:
            refused = True
        check("UDP 下 request() 抛 LinkError", refused)
    finally:
        link.disconnect()
        sender.close()


# ---------------------------------------------------------------------------
# 9：CSV 记录
# ---------------------------------------------------------------------------

def test_csv_record() -> None:
    print("\n== CSV 遥测记录 ==")
    path = os.path.join(tempfile.gettempdir(), "boat_telemetry_selftest.csv")
    if os.path.exists(path):
        os.remove(path)

    recorder = TelemetryRecorder()
    try:
        recorder.start(path)
        sample = DeviceState(
            state=2, armed=True, imu_ok=True, rc_ok=True,
            rc_thr_us=1520, rc_rud_us=1480, out_thr_us=1600, out_rud_us=1450,
            yaw_rate_dps=-12.3, yaw_deg=45.6, pid_us=-78, uptime_s=123,
            roll_deg=12.3, pitch_deg=-4.5, rate_setpoint_dps=25.0,
            rssi_dbm=-63, tcp_clients=2, ble_on=True, heap_kb=142, loop_us=4000,
            mode=1, firmware="0.4.0", has_tlm=True, frame="TLM",
            received_at=time.monotonic(), wall_time=time.time(),
        )
        recorder.write(sample)
        recorder.write(sample, frame="HB")  # frame 参数可覆盖
        check("CSV 记录两行", recorder.rows == 2, f"rows={recorder.rows}")
        recorder.stop()
        check("CSV 停止后 active=False", not recorder.active)

        with open(path, "r", newline="", encoding="utf-8-sig") as handle:
            rows = list(csv.reader(handle))
        check("CSV 表头正确", rows[0] == CSV_COLUMNS, f"{len(rows[0])} 列")
        check("CSV 行数 = 表头 + 2", len(rows) == 3, f"{len(rows)} 行")

        index = {name: i for i, name in enumerate(CSV_COLUMNS)}
        check("CSV 数值与 column 对齐",
              rows[1][index["frame"]] == "TLM" and rows[1][index["roll_deg"]] == "12.3"
              and rows[1][index["loop_us"]] == "4000" and rows[1][index["rssi_dbm"]] == "-63"
              and rows[1][index["firmware"]] == "0.4.0" and rows[2][index["frame"]] == "HB",
              f"{rows[1][:3]}...")

        # 追加模式：同一个文件再开一次，不应出现第二个表头
        again = TelemetryRecorder()
        again.start(path)
        again.write(sample)
        again.stop()
        with open(path, "r", newline="", encoding="utf-8-sig") as handle:
            rows2 = list(csv.reader(handle))
        header_count = sum(1 for row in rows2 if row and row[0] == "timestamp")
        check("CSV 追加不重复表头", len(rows2) == 4 and header_count == 1,
              f"{len(rows2)} 行，表头 {header_count} 次")
    finally:
        recorder.stop()
        if os.path.exists(path):
            os.remove(path)


# ---------------------------------------------------------------------------
# 10：BLE 缺依赖
# ---------------------------------------------------------------------------

def test_ble_without_bleak() -> None:
    print("\n== BLE（无 bleak 时的降级）==")
    try:
        import bleak  # noqa: F401
        has_bleak = True
    except Exception:
        has_bleak = False

    if has_bleak:
        print("SKIP  BLE 缺依赖分支（当前环境已安装 bleak，无法验证降级路径）")
        return

    link = BoatLink()
    raised = False
    message = ""
    started = time.monotonic()
    try:
        link.connect_ble("ESP32BoatControl", timeout=0.5)
    except LinkError as exc:
        raised = "bleak" in str(exc)
        message = str(exc)
    elapsed = time.monotonic() - started
    check("无 bleak 时 connect_ble 立即抛 LinkError",
          raised and not link.connected and elapsed < 2.0,
          f"{message} ({elapsed:.2f}s)")
    link.disconnect()


# ---------------------------------------------------------------------------
# 11：CLI 辅助输出（--monitor 的 imus=/kf=、--imu 的槽位打印）
# ---------------------------------------------------------------------------

def test_cli_helpers() -> None:
    print("\n== CLI：--monitor 的 imus=/kf= 与 --imu 输出 ==")
    import contextlib
    import io
    import subprocess

    import cli

    state = DeviceState(
        state=1, armed=False, imu_ok=True, rc_ok=True,
        rc_thr_us=1000, rc_rud_us=1500, out_thr_us=1000, out_rud_us=1500,
        imu_count=2, fuse_mode=1, kf_active=True,
        has_tlm=True, frame="TLM",
        received_at=time.monotonic(), wall_time=time.time(),
    )
    buffer = io.StringIO()
    with contextlib.redirect_stdout(buffer):
        cli._print_telemetry(state)
    line = buffer.getvalue().strip()
    check("--monitor 每行附带 imus= 与 kf=", "imus=2" in line and "kf=1" in line, line)

    buffer = io.StringIO()
    with contextlib.redirect_stdout(buffer):
        cli._print_imu({
            "n": 2, "nf": 0, "fuse": 1, "kf": 1, "sz": 2,
            "sensors": [
                {"type": "mpu6500", "bus": "spi", "pin": "4", "ok": 1, "index": 0},
                {"type": "lsm6ds3trc", "bus": "i2c", "pin": "6a", "ok": 1, "index": 1},
            ],
        })
    output = buffer.getvalue()
    check("--imu 打印槽位（型号/总线/CS/状态）",
          "mpu6500" in output and "spi:4" in output
          and "lsm6ds3trc" in output and "正常" in output,
          output.strip().replace("\n", " | "))

    # 端到端：真的起一个子进程跑 `cli.py --mock --imu`（不需要硬件）
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cli.py")
    env = dict(os.environ, PYTHONIOENCODING="utf-8")
    try:
        result = subprocess.run(
            [sys.executable, script, "--mock", "--imu"],
            capture_output=True, text=True, encoding="utf-8", errors="replace",
            timeout=30, env=env,
        )
        ok = result.returncode == 0 and "mpu6050" in (result.stdout or "")
        detail = (result.stdout or "").strip().replace("\n", " | ")[-160:]
    except Exception as exc:  # noqa: BLE001 - 子进程起不来也算失败项，不能让自测崩掉
        ok = False
        detail = f"子进程失败: {exc}"
    check("cli.py --mock --imu 端到端", ok, detail)


# ---------------------------------------------------------------------------
# 12：GUI 冒烟测试
# ---------------------------------------------------------------------------

def test_gui_smoke() -> None:
    print("\n== GUI 冒烟测试（含遥测面板/曲线/记录按钮）==")
    try:
        import tkinter as tk
    except Exception as exc:  # noqa: BLE001
        print(f"SKIP  tkinter 不可用: {exc}")
        return

    link = BoatLink(heartbeat_interval=0.1)
    mock = MockSerial()
    app = None
    try:
        try:
            root = tk.Tk()
        except Exception as exc:  # noqa: BLE001 - 无显示环境（例如无 X11）时跳过
            print(f"SKIP  无法创建 Tk 窗口（环境限制）: {exc}")
            return
        root.withdraw()

        link.connect(transport=mock)
        wait_for(lambda: link.link_ok, 2.0)

        import gui

        app = gui.TuneApp(root, link=link)
        for _ in range(15):
            root.update()
            app._poll()
            time.sleep(0.05)
        check("GUI 构建与心跳轮询", app.device_state is not None,
              f"state={app.device_state.state_name if app.device_state else '-'}")
        check("GUI 遥测面板显示 $TLM 数据",
              app.telem_vars["loop"].get().endswith("µs") and app.telem_vars["heap"].get() != "—"
              and app.telem_vars["link"].get() == "串口",
              "loop/heap/link 三个字段均已填充")
        check("GUI 曲线包含 roll/pitch",
              any(row[3] is not None and row[4] is not None for row in app._plot_data),
              f"{len(app._plot_data)} 点")

        app._on_toggle_plot_pause()
        check("GUI 曲线可暂停/继续", app._plot_paused
              and app.btn_plot_pause.cget("text") == "继续曲线")
        app._on_toggle_plot_pause()

        # 记录按钮：直接把记录器接上临时文件，验证 GUI 线程里真的在写
        csv_path = os.path.join(tempfile.gettempdir(), "boat_gui_telemetry.csv")
        if os.path.exists(csv_path):
            os.remove(csv_path)
        try:
            app.recorder.start(csv_path)
            for _ in range(6):
                root.update()
                app._poll()
                time.sleep(0.05)
            rows = app.recorder.rows
            app.recorder.stop()
            check("GUI 记录遥测写入 CSV", rows > 0 and os.path.getsize(csv_path) > 0,
                  f"{rows} 行")
        finally:
            if os.path.exists(csv_path):
                os.remove(csv_path)

        app._on_close()
        app = None
    except Exception:  # noqa: BLE001
        traceback.print_exc()
        check("GUI 构建与心跳轮询", False)
    finally:
        if app is not None:
            try:
                app._on_close()
            except Exception:  # noqa: BLE001
                pass
        try:
            link.disconnect()
        except Exception:  # noqa: BLE001
            pass


# ---------------------------------------------------------------------------
# 13：GUI 多 IMU 分组（列表 / 按钮禁用 / 融合下拉 -> set_param）
# ---------------------------------------------------------------------------

def test_gui_imu() -> None:
    print("\n== GUI IMU 分组（列表/按钮/融合下拉/未连接禁用）==")
    try:
        import tkinter as tk
    except Exception as exc:  # noqa: BLE001
        print(f"SKIP  tkinter 不可用: {exc}")
        return

    link = BoatLink(heartbeat_interval=0.1)
    mock = MockSerial()
    app = None
    try:
        try:
            root = tk.Tk()
        except Exception as exc:  # noqa: BLE001 - 无显示环境
            print(f"SKIP  无法创建 Tk 窗口（环境限制）: {exc}")
            return
        root.withdraw()

        import gui

        # 先不连接：IMU 操作控件必须全部禁用（和「连接」按钮的状态联动）
        app = gui.TuneApp(root, link=link)
        check("GUI 存在 IMU 分组（列表/按钮/下拉/输入框）",
              app.imu_list.winfo_exists() and app.btn_imu_scan.winfo_exists()
              and app.btn_imu_auto.winfo_exists() and app.btn_imu_del.winfo_exists()
              and app.imu_fuse_box.winfo_exists() and app.imu_pin_entry.winfo_exists())
        disabled = [
            str(app.btn_imu_scan.cget("state")),
            str(app.btn_imu_auto.cget("state")),
            str(app.btn_imu_del.cget("state")),
            str(app.btn_imu_add.cget("state")),
            str(app.imu_fuse_box.cget("state")),
            str(app.imu_pin_entry.cget("state")),
        ]
        check("GUI 未连接时 IMU 控件禁用", all(value == "disabled" for value in disabled),
              str(disabled))

        link.connect(transport=mock)
        wait_for(lambda: link.link_ok, 2.0)
        app._set_connected_ui(True)
        check("GUI 连接后 IMU 控件可用",
              str(app.btn_imu_scan.cget("state")) != "disabled"
              and str(app.imu_fuse_box.cget("state")) == "readonly")

        # 先让 $TLM 进来（遥测面板/融合状态要用到）
        for _ in range(10):
            root.update()
            app._poll()
            time.sleep(0.03)

        # 手工加一路 SPI 传感器（模拟"CS 不是默认 4/13"），再点「重新扫描」按钮。
        # 注意：自测里没有跑 mainloop，后台线程里的 root.after 会报
        # "main thread is not in main loop"，所以这里分两步验证：
        #   1) 按钮回调确实把 _imu_scan_worker 丢给了后台线程（用假的 worker 记录）；
        #   2) 在主线程直接跑真实 worker，等价于那根线程跑完后的效果。
        link.imu_add("spi", 13, "mpu6500")
        called: list = []
        real_scan_worker = app._imu_scan_worker
        app._imu_scan_worker = lambda: called.append("scan")  # type: ignore[method-assign]
        app._on_imu_scan()
        app._imu_scan_worker = real_scan_worker  # type: ignore[method-assign]
        check("GUI『重新扫描』按钮触发后台扫描", wait_for(lambda: called == ["scan"], 1.0),
              str(called))

        app._imu_scan_worker()  # 主线程同步执行真实 worker
        root.update()           # 处理 worker 里 root.after(0, ...) 排队的刷新
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and app.imu_list.size() < 2:
            root.update()
            time.sleep(0.02)
        rows = [app.imu_list.get(index) for index in range(app.imu_list.size())]
        check("GUI IMU 列表行文本正确",
              rows == ["0  mpu6050  i2c:68  正常", "1  mpu6500  spi:13  正常"],
              str(rows))

        # 2 个传感器 + fuse=1 自动 -> 状态行应显示"卡尔曼（2 个传感器）"
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and "卡尔曼" not in app.imu_status_var.get():
            root.update()
            app._poll()
            time.sleep(0.02)
        status = app.imu_status_var.get()
        check("GUI 融合状态文字（卡尔曼 / 传感器数）",
              "卡尔曼" in status and "2 个传感器" in status, status)

        # 融合方式下拉切到"2 强制卡尔曼"：先验证下拉事件把值交给下发 worker，
        # 再同步跑真实 worker，确认真的调用了 set_param("fuse", 2)。
        fuse_called: list = []
        real_fuse_worker = app._imu_fuse_worker
        app._imu_fuse_worker = lambda value: fuse_called.append(value)  # type: ignore[method-assign]
        app.imu_fuse_var.set(gui.FUSE_LABEL_BY_VALUE[2])
        app._on_imu_fuse_changed()
        app._imu_fuse_worker = real_fuse_worker  # type: ignore[method-assign]
        check("GUI 融合下拉切换把 fuse=2 交给下发线程",
              wait_for(lambda: fuse_called == [2], 1.0), str(fuse_called))

        app._imu_fuse_worker(2)
        root.update()
        check("GUI 融合下拉切换调用 set_param(fuse=2)",
              abs(mock.param("fuse") - 2.0) < 1e-6,
              f"fuse={mock.param('fuse')}")

        # 等下一次 $TLM 把 fuse=2 带回来，再核对遥测面板的两项
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and "卡尔曼" not in app.telem_vars["fuse"].get():
            root.update()
            app._poll()
            time.sleep(0.02)
        check("GUI 遥测面板显示 IMU 数量 / 融合方式",
              app.telem_vars["imu_count"].get() == "2 个"
              and "卡尔曼" in app.telem_vars["fuse"].get(),
              f"{app.telem_vars['imu_count'].get()} / {app.telem_vars['fuse'].get()}")

        # 失败项 / unknown 的显示：临时换一份快照，只验证纯渲染分支
        link.imu = {
            "n": 0, "nf": 2, "fuse": 1, "kf": 0, "sz": 2,
            "sensors": [
                {"type": "unknown", "bus": "i2c", "pin": "6a", "ok": 0, "index": 0},
                {"type": "mpu6500", "bus": "spi", "pin": "4", "ok": 0, "index": 1},
            ],
        }
        app._refresh_imu_list()
        rows = [app.imu_list.get(index) for index in range(app.imu_list.size())]
        check("GUI 失败槽位显示『失败』、unknown 显示『未知』",
              len(rows) == 2 and "失败" in rows[0] and "未知" in rows[0]
              and "失败" in rows[1], str(rows))

        app._on_close()
        app = None
    except Exception:  # noqa: BLE001
        traceback.print_exc()
        check("GUI IMU 分组测试未抛异常", False)
    finally:
        if app is not None:
            try:
                app._on_close()
            except Exception:  # noqa: BLE001
                pass
        try:
            link.disconnect()
        except Exception:  # noqa: BLE001
            pass


def main() -> int:
    # Windows 控制台默认是 GBK：万一输出里有它编不出来的字符（例如 µ），
    # 让 print 用 "?" 代替而不是抛 UnicodeEncodeError——自测不能因为显示问题失败。
    try:
        sys.stdout.reconfigure(errors="replace")  # type: ignore[attr-defined]
    except Exception:  # noqa: BLE001 - 老环境/被替换的 stdout 没有 reconfigure
        pass

    print("ESP32BoatControl 上位机自测（模拟设备，无需硬件，无需 pyserial/bleak）")

    test_protocol()
    test_tuning_lifecycle()
    test_flash_and_param_file()
    test_tlm_parsing()
    test_extended_commands()
    test_imu_parsing()
    test_imu_commands()
    test_imu_params()
    test_mock_imu_multi()
    test_tcp_link()
    test_udp_link()
    test_csv_record()
    test_ble_without_bleak()
    test_cli_helpers()
    test_gui_smoke()
    test_gui_imu()

    print("\n===== 结果 =====")
    print(f"通过 {len(_passed)} 项，失败 {len(_failed)} 项")
    if _failed:
        for name in _failed:
            print(f"  失败: {name}")
        return 1
    print("全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
