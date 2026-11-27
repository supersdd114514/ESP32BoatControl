"""
cli.py — 终端版调参工具 / 硬件快速验证工具（支持串口 / WiFi-TCP / BLE / UDP）。

用法::

    python host/cli.py COM3                          # 连真实板子（串口）
    python host/cli.py --mock                        # 练习/演示，用模拟设备
    python host/cli.py --tcp 192.168.4.1:5765        # WiFi 遥测/调参主链路
    python host/cli.py --ble ESP32BoatControl        # 蓝牙 NUS 透传
    python host/cli.py --udp 5766 --monitor          # 只监听 UDP 遥测（只收不发）
    python host/cli.py COM3 --monitor --csv t.csv    # 只看遥测并落盘
    python host/cli.py COM3 --dump                   # 一次性读取全部参数后退出
    python host/cli.py COM3 --flash-save             # 把当前参数存进板载 Flash
    python host/cli.py COM3 --flash-load             # 从板载 Flash 重新载入参数
    python host/cli.py COM3 --flash-info             # 查看板载参数存储状态
    python host/cli.py COM3 --save-params a.json     # 导出参数表文件
    python host/cli.py COM3 --load-params a.json     # 从参数表文件写入设备

交互说明
--------
* 直接输入命令并回车（与固件命令表一致，如 `kp 2.5`、`mode cascade`、`save`）；
* 以 `/` 开头的行 = 把 `/` 后面的内容**原样透传**给设备，例如
  `/imu`、`/imu scan`、`/imu auto`、`/imu add i2c 6a lsm6ds3trc`、`/imu del 0`、
  `/kp 3.2`——本地只认下面几个"看状态/退出"的斜杠命令，其余一律交给固件；
* 空行 = 发一次心跳，同时打印当前状态；
* `/state` 打印最近一帧心跳解析结果；`/tlm` 让设备立即回一帧遥测；`/net` 查网络状态；
  `/imu` 查多 IMU 列表与融合状态；`/dump` 读取全部参数；`/q` 退出；
* 本工具后台每 0.2s 自动发心跳，所以连接期间设备一直处于调参模式；
* `--monitor` 不进入交互，只打印每帧遥测（每行带 `imus=` / `kf=`）；
  `--csv PATH` 把每帧 $HB/$TLM 追加写成 CSV；`--imu` 读一次 IMU 列表后退出。
"""

from __future__ import annotations

import argparse
import sys
import time

from boatlink import (
    DEFAULT_TCP_PORT,
    DEFAULT_UDP_PORT,
    FUSE_MODE_SHORT,
    LINK_KIND_NAMES,
    BoatLink,
    DeviceState,
    LinkError,
    TelemetryRecorder,
    imu_sensor_text,
    parse_host_port,
)


def _print_state(state: DeviceState) -> None:
    link_status = "OK" if state.rc_ok else "LOST"
    print(
        f"  状态={state.state_name:<8} 解锁={'是' if state.armed else '否'} "
        f"IMU={'OK' if state.imu_ok else 'NG'} 接收机={link_status:<4} "
        f"rc={state.rc_thr_us}/{state.rc_rud_us}us out={state.out_thr_us}/{state.out_rud_us}us "
        f"gz={state.yaw_rate_dps:6.1f}dps yaw={state.yaw_deg:7.1f}deg pid={state.pid_us}us"
    )
    if state.has_tlm:
        print(
            f"  roll={state.roll_deg:+6.1f}deg pitch={state.pitch_deg:+6.1f}deg "
            f"sp={state.rate_setpoint_dps:+7.1f}dps mode={state.mode_name:<7} "
            f"rssi={state.rssi_dbm}dBm tcp={state.tcp_clients} ble={'开' if state.ble_on else '关'} "
            f"heap={state.heap_kb}KB loop={state.loop_us}us fw={state.firmware}"
        )


def _print_telemetry(state: DeviceState) -> None:
    """--monitor 模式的一行式遥测输出。

    * 有 `$TLM` 就只打 `$TLM`（避免 20Hz 遥测 + 5Hz 心跳把屏幕刷成两倍长）；
    * 只有 `$HB`（旧固件 / 遥测关闭）时打心跳摘要，确保链路还活着看得见；
    * flush=True：输出被重定向到文件/管道时也能实时看到（否则块缓冲会憋住）。

    多 IMU：每行都带 `imus=`（读取正常的传感器数）与 `kf=`（本周期是否在用
    卡尔曼），`--monitor` 直接 grep 这两个字段就能判断融合有没有生效。
    """
    stamp = time.strftime("%H:%M:%S")
    if state.frame == "TLM" and state.has_tlm:
        mode = "cascade" if state.mode == 1 else ("single" if state.mode == 0 else f"?{state.mode}")
        print(
            f"[{stamp}] TLM st={state.state_name:<8} arm={int(state.armed)} "
            f"rc={state.rc_thr_us}/{state.rc_rud_us} out={state.out_thr_us}/{state.out_rud_us} "
            f"gz={state.yaw_rate_dps:+7.1f} yaw={state.yaw_deg:+7.1f} "
            f"roll={state.roll_deg:+6.1f} pit={state.pitch_deg:+6.1f} sp={state.rate_setpoint_dps:+7.1f} "
            f"mode={mode:<7} rssi={state.rssi_dbm:>4} tcp={state.tcp_clients} ble={int(state.ble_on)} "
            f"heap={state.heap_kb}KB loop={state.loop_us}us up={state.uptime_s}s fw={state.firmware} "
            f"imus={state.imu_count} fuse={state.fuse_mode} kf={int(state.kf_active)}",
            flush=True,
        )
    elif not state.has_tlm:
        print(
            f"[{stamp}] HB  st={state.state_name:<8} arm={int(state.armed)} "
            f"rc={state.rc_thr_us}/{state.rc_rud_us} out={state.out_thr_us}/{state.out_rud_us} "
            f"gz={state.yaw_rate_dps:+7.1f} yaw={state.yaw_deg:+7.1f} up={state.uptime_s}s "
            f"imus={state.imu_count} kf={int(state.kf_active)}",
            flush=True,
        )


def _print_imu(imu: dict) -> None:
    """打印一帧 `$IMU` 的摘要 + 每个槽位一行（CLI 的 --imu / 交互 /imu 共用）。"""
    sensors = list(imu.get("sensors", []) or [])
    fuse = int(imu.get("fuse", 0) or 0)
    print(
        f"  IMU: 正常={imu.get('n', 0)} 失败={imu.get('nf', 0)} "
        f"槽位={imu.get('sz', len(sensors))} "
        f"融合={fuse} {FUSE_MODE_SHORT.get(fuse, '?')} "
        f"kf={int(imu.get('kf', 0) or 0)}"
    )
    for position, sensor in enumerate(sensors):
        try:
            index = int(sensor.get("index", position))
        except (TypeError, ValueError):
            index = position
        print("    " + imu_sensor_text(index, sensor))


def _wait_tuning(link: BoatLink, timeout: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if link.link_ok and link.tuning:
            return True
        time.sleep(0.02)
    return False


def _wait_first_frame(link: BoatLink, timeout: float = 3.0) -> bool:
    """UDP 只读链路等第一帧遥测（没有心跳可等）。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if link.device.received_at:
            return True
        time.sleep(0.02)
    return False


def _print_params(params: dict) -> None:
    for name in sorted(params):
        print(f"  {name:>10} = {params[name]:g}")
    print(f"共 {len(params)} 个参数")


def _print_net(info: dict) -> None:
    print(
        f"  模式={info.get('mode')}  IP={info.get('ip')}  端口={info.get('port')}  "
        f"TCP客户端={info.get('clients')}  RSSI={info.get('rssi')}dBm  "
        f"BLE={'开' if info.get('ble_on') else '关'}"
        f"{'（已连接）' if info.get('ble_conn') else ''}  SSID={info.get('ssid')}"
    )


def main(argv: list[str]) -> int:
    # 控制台编码兜底：设备回传的固件版本等文本可能含本地编码编不出来的字符，
    # 用 "?" 代替而不是让工具崩掉。
    try:
        sys.stdout.reconfigure(errors="replace")  # type: ignore[attr-defined]
    except Exception:  # noqa: BLE001
        pass

    parser = argparse.ArgumentParser(description="ESP32BoatControl 终端调参工具（串口/TCP/BLE/UDP）")

    parser.add_argument("port", nargs="?", help="串口名，例如 COM3 / /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200, help="波特率（固件固定 115200）")
    parser.add_argument("--mock", action="store_true", help="使用模拟设备（无需硬件）")
    parser.add_argument("--tcp", metavar="HOST[:PORT]",
                        help=f"WiFi(TCP) 链路，例如 192.168.4.1:{DEFAULT_TCP_PORT} 或 boat.local")
    parser.add_argument("--ble", metavar="NAME", help="BLE 链路（Nordic UART Service），填设备名")
    parser.add_argument("--udp", nargs="?", const=str(DEFAULT_UDP_PORT), metavar="PORT",
                        help=f"UDP 遥测监听端口（默认 {DEFAULT_UDP_PORT}，只收不发）")
    parser.add_argument("--monitor", action="store_true", help="只打印遥测，不进入交互")
    parser.add_argument("--csv", metavar="PATH", help="把每帧遥测追加写入 CSV 文件")
    parser.add_argument("--dump", action="store_true", help="读取全部参数后退出")
    parser.add_argument("--imu", action="store_true", help="读取 IMU 传感器列表与融合状态后退出")
    parser.add_argument("--flash-save", action="store_true", help="把当前参数保存到板载 Flash 后退出")
    parser.add_argument("--flash-load", action="store_true", help="从板载 Flash 重新载入参数后退出")
    parser.add_argument("--flash-info", action="store_true", help="打印板载参数存储状态后退出")
    parser.add_argument("--save-params", metavar="FILE", help="读取设备参数并保存成参数表文件后退出")
    parser.add_argument("--load-params", metavar="FILE", help="把参数表文件写入设备后退出")
    args = parser.parse_args(argv)

    # 恰好一种链路：旧用法（位置参数）依然是默认的串口
    sources = [
        bool(args.mock), bool(args.tcp), bool(args.ble),
        args.udp is not None, bool(args.port),
    ]
    if sum(sources) > 1:
        parser.error("只能指定一种链路：串口名 / --mock / --tcp / --ble / --udp")
    if sum(sources) == 0:
        parser.error("需要一种链路：串口名（如 COM3）/ --mock / --tcp / --ble / --udp")

    recorder = TelemetryRecorder()
    if args.csv:
        try:
            recorder.start(args.csv)
        except Exception as exc:  # noqa: BLE001
            print(f"无法写入 CSV 文件: {exc}")
            return 1

    def on_state(state: DeviceState) -> None:
        # 记录在前：即使 --monitor 不打印，CSV 也要完整
        if recorder.active:
            recorder.write(state)
        if args.monitor:
            _print_telemetry(state)

    def on_log(text: str) -> None:
        # 监听模式下屏蔽逐条收发日志（20Hz 心跳会把屏幕刷爆），只保留重要提示
        if args.monitor and (text.startswith("-> ") or text.startswith("<- ")):
            return
        print(f"  {text}")

    link = BoatLink(on_state=on_state, on_log=on_log)

    try:
        if args.mock:
            from mock_device import MockSerial

            link.connect(transport=MockSerial())
            print("已连接模拟设备")
        elif args.tcp:
            try:
                host, port = parse_host_port(args.tcp, DEFAULT_TCP_PORT)
            except ValueError as exc:
                parser.error(str(exc))
            link.connect_tcp(host, port)
            print(f"已连接 TCP {host}:{port}")
        elif args.ble:
            link.connect_ble(args.ble)
            print(f"已连接 BLE {args.ble}")
        elif args.udp is not None:
            try:
                udp_port = int(args.udp)
            except ValueError:
                parser.error(f"--udp 端口不合法: {args.udp!r}")
            link.connect_udp(udp_port)
            print(f"正在监听 UDP {udp_port}（只读链路，只收不发）")
        else:
            link.connect(args.port, args.baud)
            print(f"已打开 {args.port} @ {args.baud} 8N1")
    except Exception as exc:  # noqa: BLE001
        print(f"打开链路失败: {exc}")
        recorder.stop()
        return 1

    exit_code = 0
    try:
        kind_label = LINK_KIND_NAMES.get(link.link_kind, link.link_kind)

        if link.readonly:
            # UDP 只读：没有心跳可等，只能等设备广播
            if _wait_first_frame(link, 3.0):
                print(f"已收到遥测（{kind_label}）")
                _print_state(link.device)
            else:
                print("警告：3s 内没收到遥测广播，确认设备已开启 UDP 广播（udpb on）")
        elif not _wait_tuning(link):
            print("警告：还没收到心跳应答，设备可能未进入调参模式（继续尝试）")
        else:
            print(f"设备已进入调参模式: proto={link.proto} fw={link.firmware} params={link.param_count}")

        # ---- 一次性动作（与旧版一致）----
        if args.dump:
            _print_params(link.dump_params())
            return 0
        if args.imu:
            _print_imu(link.imu_info())
            return 0
        if args.flash_save:
            link.save_flash()
            print("已保存到板载 Flash（掉电不丢）")
            return 0
        if args.flash_load:
            link.load_flash()
            print("已从板载 Flash 重新载入参数")
            return 0
        if args.flash_info:
            info = link.flash_info()
            print(f"板载参数: stored={info.get('stored')} loaded={info.get('loaded')} "
                  f"count={info.get('count')} saves={info.get('saves')}")
            return 0
        if args.save_params:
            params = link.save_params_to_file(args.save_params)
            print(f"参数表已保存到 {args.save_params}（{len(params)} 项）")
            return 0
        if args.load_params:
            applied, skipped = link.apply_params_from_file(args.load_params)
            print(f"参数表写入完成: 成功 {len(applied)} 项")
            if skipped:
                print(f"忽略设备不认识的参数: {', '.join(skipped)}")
            print("提示: 需要掉电保存请再执行 --flash-save 或命令 save")
            return 0

        # ---- 纯监听模式 ----
        if args.monitor:
            print(f"遥测监听中（{kind_label}），Ctrl-C 退出"
                  + (f"，同时写入 {args.csv}" if args.csv else ""))
            try:
                while True:
                    time.sleep(0.2)
                    if not link.connected:
                        print("链路已断开，停止监听")
                        break
            except KeyboardInterrupt:
                print()
            return 0

        # ---- 交互模式 ----
        print("输入命令（空行=心跳，/state=状态，/tlm=读遥测，/net=网络，/imu=IMU 列表，"
              "/dump=读参数，/q=退出）")
        print("提示：其它 /xxx 会去掉 / 后原样发给设备，例如 /imu scan、"
              "/imu add i2c 6a lsm6ds3trc、/kp 3.2")
        if link.readonly:
            print("注意：UDP 为只读链路，命令不会发送；建议加 --monitor")
        while True:
            try:
                line = input("cmd> ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break

            if line in ("/q", "/quit", "exit", "quit"):
                break
            if line == "":
                link.heartbeat()
                time.sleep(0.08)
                if link.device.received_at:
                    _print_state(link.device)
                continue
            if line == "/state":
                _print_state(link.device)
                continue
            if line == "/tlm":
                try:
                    _print_state(link.get_tlm())
                except LinkError as exc:
                    print(f"读遥测失败: {exc}")
                continue
            if line == "/net":
                try:
                    _print_net(link.net_info())
                except LinkError as exc:
                    print(f"读取网络状态失败: {exc}")
                continue
            if line == "/dump":
                try:
                    _print_params(link.dump_params())
                except LinkError as exc:
                    print(f"读参数失败: {exc}")
                continue

            if line.startswith("/"):
                # 通用斜杠透传：去掉开头的 "/" 后把整行原样发给设备。
                # 这样 /imu、/imu scan、/imu auto、/imu add i2c 6a lsm6ds3trc、
                # /imu del 0、/imu info 0 都不用在客户端重新实现一遍解析——命令
                # 语义永远以固件为准，固件以后加新命令这边自动可用。
                command = line[1:].strip()
                if not command:
                    continue
                try:
                    reply = link.request(command, timeout=3.0)
                except LinkError as exc:
                    print(f"命令失败: {exc}")
                    continue
                for text in reply:
                    print(f"  {text}")
                # imu 系列命令的 $IMU 帧被后端吃掉解析，这里补打人类可读的列表
                if command.split()[0].lower() == "imu":
                    _print_imu(link.imu)
                continue

            if not link.send(line):
                print("  （该链路为只读，命令未发送）")
            time.sleep(0.12)  # 给设备留出响应时间（响应由后台日志回调打印）
    except LinkError as exc:
        print(f"链路错误: {exc}")
        exit_code = 1
    finally:
        try:
            link.leave_tuning()
            time.sleep(0.05)
        except Exception:  # noqa: BLE001
            pass
        link.disconnect()
        if recorder.active:
            rows = recorder.rows
            recorder.stop()
            print(f"遥测已写入 {args.csv}（{rows} 行）")
    return exit_code


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
