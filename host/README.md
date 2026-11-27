# ESP32BoatControl 上位机（Python 调参 / 遥测工具）

给气垫船飞控板用的调参上位机：**即插即调**，连上就调，断开 1s 后设备自动退出调参模式。
本目录从 STM32 版地面站移植而来，针对 ESP32 固件增加了 **WiFi(TCP) / BLE / UDP 遥测** 三种
新链路和 `$TLM` 扩展遥测帧，同时**完全保留**原来的串口链路与 `$HB` 协议。

- 只依赖标准库 + **可选** 的 `pyserial`（串口）、`bleak`（BLE）；两者都是 lazy import，
  没装也能跑 GUI 的 `--mock`、CLI 的 TCP/UDP 链路和全部自测。
- tkinter 是 Python 自带，不用装。

## 快速开始

```bash
pip install -r requirements.txt      # 可选：pyserial（串口）；BLE 另装 bleak

python gui.py                        # 图形界面（默认串口，也可选 WiFi/BLE/UDP）
python gui.py --mock                 # 没有硬件时，用模拟设备演示完整功能

python cli.py COM3                   # 串口（Linux 如 /dev/ttyUSB0）
python cli.py --mock                 # 串口 + 模拟设备
python cli.py --tcp 192.168.4.1:5765 # WiFi 遥测/调参主链路
python cli.py --ble ESP32BoatControl # 蓝牙（需要 bleak）
python cli.py --udp 5766 --monitor   # 只监听 UDP 遥测（只收不发）

python selftest.py                   # 无硬件自测（94 项，无需 pyserial/bleak）

# 本地模拟一块设备，专门用来验证 TCP 链路（无需硬件）
python mock_device.py --tcp 5765
python cli.py --tcp 127.0.0.1:5765 --monitor --csv tlm.csv
```

串口参数固定 **115200 8-N-1**（与固件一致）；TCP 默认端口 **5765**，UDP 广播默认端口 **5766**。

## 四种链路

| 链路 | GUI | CLI | 后端 API | 说明 |
| --- | --- | --- | --- | --- |
| 串口 `serial` | 链路类型选「串口」，选端口 | `cli.py COM3` | `link.connect("COM3")` | 原行为，pyserial 可选依赖；发心跳 |
| WiFi `tcp` | 选「WiFi(TCP)」，填 `192.168.4.1:5765` | `cli.py --tcp 192.168.4.1:5765` | `link.connect_tcp("192.168.4.1", 5765)` | 遥测/调参主链路；同一套命令协议；发心跳 |
| BLE `ble` | 选「BLE」，填设备名 | `cli.py --ble ESP32BoatControl` | `link.connect_ble("ESP32BoatControl")` | Nordic UART Service（NUS）；需要 bleak；发心跳 |
| UDP `udp` | 选「UDP(仅监听)」，填本地端口 | `cli.py --udp 5766 --monitor` | `link.connect_udp(5766)` | **单向只读**：只收 `$TLM` 广播，`send()` 返回 False；不心跳 |

实现上四种链路都收敛到同一个最小接口 `write(bytes)` / `readline()` / `close()`（可选
`in_waiting`），所以读线程、心跳线程、`request()` 命令/响应、日志全部是同一套代码。

几点行为约定：

- `link.link_kind` 记录当前链路类型（`"serial"` / `"tcp"` / `"udp"` / `"ble"`），GUI 显示用。
- UDP 链路下 `send()` **返回 False** 并在日志里提示"只读链路"，`request()` 直接抛
  `LinkError`——绝不伪造"命令已发送"。
- TCP 断线由读线程检测（对端关闭 → `connected=False`、`link_ok=False`），
  调用方可以据此重连；`readline()` 有读超时，不会忙等。
- BLE 在后台线程里跑一个 asyncio 事件循环（bleak 是 async 客户端），notify 数据切行后
  交给同一套 `_dispatch`。
- 参数表文件格式**没有变**（仍是 `STM32BoatControl.params` v1），ESP32 与 STM32 版
  导出的参数表可以互相直接使用。

## 结构（后端 / 前端分离）

```
host/
├── boatlink.py     后端：多传输链路、心跳、命令/响应、$HB/$TLM/$NET 解析、CSV 记录
├── gui.py          前端：tkinter（参数 / 实时状态 / 遥测 / 曲线 / 台架 / 日志）
├── cli.py          终端版（串口/TCP/BLE/UDP + monitor + csv）
├── mock_device.py  模拟设备：同样的协议/限幅/心跳超时，另带 TCP 服务器模式
├── selftest.py     无硬件自测（协议 + 遥测 + TCP + UDP + CSV + GUI 冒烟）
├── requirements.txt
└── parameter_iteration/  参数表 JSON（历史迭代记录）
```

后端脱离 GUI 也能用：

```python
from boatlink import BoatLink

link = BoatLink(heartbeat_interval=0.2)   # 200ms 一次心跳
link.connect("COM3")                      # 串口；或 link.connect_tcp("192.168.4.1")
link.connect_tcp("192.168.4.1", 5765)     # WiFi 主链路
print(link.dump_params())                 # 读全部参数（含 telemhz）
link.set_param("kp", 2.5)                 # 写参数（返回设备实际生效值，已限幅）
link.set_telemetry(20)                    # 遥测推送 20Hz（0=关闭）
state = link.get_tlm()                    # 立即要一帧 $TLM，返回解析后的 DeviceState
print(state.roll_deg, state.pitch_deg, state.rssi_dbm, state.loop_us)
print(link.net_info())                    # {'mode': 'ap', 'ip': '192.168.4.1', ...}
link.set_wifi("MyBoat", "secret123")      # 保存 WiFi 账号并重连
link.wifi_enable(True); link.ble_enable(False)
link.set_udp_broadcast(True)              # 打开设备 UDP 广播遥测
link.save_flash()                         # 参数写进板载 Flash（掉电不丢）
link.save_params_to_file("boat.json")     # 导出参数表文件
link.apply_params_from_file("boat.json")  # 从文件批量写入
link.disconnect()
```

只监听 UDP（不需要连设备，等广播即可）：

```python
link = BoatLink(on_state=lambda s: print(s.roll_deg, s.pitch_deg))
link.connect_udp(5766, "0.0.0.0")
```

## 协议

设备端仍是 **ASCII 行协议，每帧以 `\r\n` 结束**。命令/响应、`$P`、`$F`、`$READY`、`$BYE`
都与 STM32 版一致；新增三样东西：`$TLM`（扩展遥测）、`$NET`（网络状态）、若干新命令。

### `$HB` — 心跳状态（15 字段，**完全不变**）

```
$HB,proto,tuning,state,armed,imu,rcok,rcT,rcR,outT,outR,gz10,yaw10,pidus,uptime
```

旧版 GUI 行为不变：`DeviceState` 的 `proto/tuning/state/armed/imu_ok/rc_ok/rc_thr_us/
rc_rud_us/out_thr_us/out_rud_us/yaw_rate_dps/yaw_deg/pid_us/uptime_s` 仍由它填充。
收到 `$HB` 也算"链路活着"（刷新 `link_ok`）。

### `$TLM` — 扩展遥测（key=value，固件主动推送或 `tlm` 命令触发）

```
$TLM,proto=2,up=<秒>,st=<0..5>,arm=<0|1>,imu=<0|1>,rc=<0|1>,thr=<us>,rud=<us>,
     othr=<us>,orud=<us>,gz=<dps×10>,yaw=<deg×10>,pid=<us>,roll=<deg×10>,
     pit=<deg×10>,sp=<dps×10>,mode=<0|1>,rssi=<dBm>,tcp=<客户端数>,ble=<0|1>,
     heap=<KB>,loop=<控制周期us>,fw=<固件版本>
```

| key | 含义 | 单位 / 换算 | DeviceState 字段 |
| --- | --- | --- | --- |
| `proto` | 遥测帧版本（=2） | 整数 | 不覆盖 `proto`（那是调参协议版本 1，见下） |
| `up` | 运行时间 | 秒 | `uptime_s` |
| `st` | 控制状态 | 0..5（INIT/WAIT_ARM/ARMED/FAILSAFE/BENCH/FAULT） | `state` |
| `arm` | 解锁 | 0/1 | `armed` |
| `imu` | 陀螺在线 | 0/1 | `imu_ok` |
| `rc` | 接收机有效 | 0/1 | `rc_ok` |
| `thr` / `rud` | 接收机油门/舵 | µs | `rc_thr_us` / `rc_rud_us` |
| `othr` / `orud` | 输出油门/舵 | µs | `out_thr_us` / `out_rud_us` |
| `gz` | 偏航角速度 | **dps×10** → ÷10 | `yaw_rate_dps` |
| `yaw` | 航向角 | **deg×10** → ÷10 | `yaw_deg` |
| `pid` | PID 修正 | µs | `pid_us` |
| `roll` | 横滚角 | **deg×10** → ÷10 | `roll_deg` |
| `pit` | 俯仰角 | **deg×10** → ÷10 | `pitch_deg` |
| `sp` | 目标角速度 | **dps×10** → ÷10 | `rate_setpoint_dps` |
| `mode` | 控制模式 | 0=单环 / 1=串级 | `mode` |
| `rssi` | WiFi 信号 | dBm（负数；无 WiFi 时 0） | `rssi_dbm` |
| `tcp` | TCP 客户端数 | 整数 | `tcp_clients` |
| `ble` | BLE 是否已有连接 | 0/1 | `ble_on` |
| `heap` | 空闲堆 | KB | `heap_kb` |
| `loop` | 控制环平均周期 | µs | `loop_us` |
| `fw` | 固件版本 | 字符串 | `firmware` |

解析规则（`boatlink._handle_telemetry`）：

- **按 key 匹配**，不依赖字段顺序，所以固件以后调顺序不会影响上位机；
- **未知 key 直接忽略**（不会报错，也不会写进 DeviceState）；
- **缺 key 时保留上一帧的值**（`$HB` 与 `$TLM` 是同一台设备的两种视图，合并成同一个快照）；
- 收到 `$TLM` 与收到 `$HB` 一样刷新 `link_ok`（`$TLM` 也是"链路活着"的证据）；
- `DeviceState.has_tlm` 标记"这一份快照里有没有遥测数据"：只收到 `$HB` 时为 False，
  GUI 的遥测面板就显示"—"。

> **串口默认不订阅周期性遥测**：固件的串口链路默认不接收按 `telemhz` 推送的帧（避免刷屏），
> 需要显式发一次 `telem 20`（GUI：遥测分组里设置频率点『应用』）之后才开始周期推送；
> TCP 与 BLE 链路默认订阅。`tlm` 查询命令在任何链路都会立即回一帧，不受订阅影响。
> 所以串口连上后如果遥测面板一直是"—"，先发 `telem 20` 即可。


> 注意：`$TLM` 里的 `proto=2` 是**遥测帧自己的版本**，与 `$HB`/`$READY` 的 `proto=1`
> （调参协议版本）不是一回事，所以 `link.proto` 仍由握手决定，不会被遥测帧改成 2。

### `$NET` — 网络状态（`net` 命令的应答，固定 8 字段）

```
$NET,<mode>,<ip>,<port>,<clients>,<rssi>,<ble_on>,<ble_conn>,<ssid>
```

| 字段 | 说明 |
| --- | --- |
| `mode` | `off` / `ap` / `sta` |
| `ip` | 设备当前 IP |
| `port` | TCP 服务端口（默认 5765） |
| `clients` | 已连接的 TCP 客户端数 |
| `rssi` | dBm；`off` 时为 0 |
| `ble_on` | BLE 是否开启（0/1） |
| `ble_conn` | BLE 是否已有连接（0/1） |
| `ssid` | 当前 SSID，**放最后且不含逗号**（可能含空格/短横线） |

`link.net_info()` 返回同样的 8 个键（`ble_on`/`ble_conn` 为 bool、`port`/`clients`/`rssi` 为 int）。

### 新增命令

| 命令 | 应答 | 说明 |
| --- | --- | --- |
| `net` | `$NET,...` + `OK net` | 查询网络状态 |
| `wifi <ssid> <pass>` | `OK wifi saved` / `ERR ...` | 保存账号并重连（SSID/密码不能含空格） |
| `wifi on` / `wifi off` | `OK wifi on/off` | 开关 WiFi |
| `wifi status` | 若干行 + `OK wifi status` | 打印当前状态 |
| `ble on` / `ble off` | `OK ble on/off` | 开关 BLE |
| `telem <0..50>` | `OK telem hz=N` | 主动推送频率，0=关闭 |
| `telem on` / `telem off` | `OK telem hz=N` | on=恢复上次频率（默认 20） |
| `udpb on` / `udpb off` | `OK udpb on/off` | UDP 广播遥测开关 |
| `tlm` | `$TLM,...` + `OK tlm` | 立即回一帧遥测 |

原有命令（`hello/hb/dump/get/set/mode/bench/thr/rud/stop/cal/zero/defaults/save/load/flash/
reset/bye/help/version/status`）全部保留，语义不变。

### 参数表新增 `telemhz`

默认 **20**，范围 **0~50**（Hz，0=关闭主动推送）。所以 `dump` 会多一行：

```
$P,telemhz,20
```

它是普通参数，`get/set/dump/save/load`、参数表文件、GUI 参数区都能正常处理；
GUI 的「遥测频率」输入框和 `link.set_telemetry(hz)` 最终也是写这个参数（走 `telem` 命令）。

## CSV 遥测记录

GUI 的「记录遥测」按钮、CLI 的 `--csv PATH`、以及 `boatlink.TelemetryRecorder` 三者
共用同一套列定义（`boatlink.CSV_COLUMNS` / `csv_row()`）：

- 文件用 `utf-8-sig` 打开，Excel/WPS 直接双击不开乱码；
- **追加**写入：文件不存在或为空时才写表头，重复点「记录遥测」不会出现两行表头；
- 每帧 `$HB`/`$TLM` 各写一行（`frame` 列区分来源），每行写盘后 flush，崩溃最多丢最后一行；
- 时间戳是本地时间，精确到毫秒。

列（25 列，顺序固定）：

```
timestamp, frame, proto, state, armed, imu_ok, rc_ok, rc_thr_us, rc_rud_us,
out_thr_us, out_rud_us, yaw_rate_dps, yaw_deg, pid_us, uptime_s, roll_deg,
pitch_deg, rate_setpoint_dps, mode, rssi_dbm, tcp_clients, ble_on, heap_kb,
loop_us, firmware
```

示例（前两行）：

```csv
timestamp,frame,proto,state,armed,imu_ok,rc_ok,rc_thr_us,rc_rud_us,out_thr_us,out_rud_us,yaw_rate_dps,yaw_deg,pid_us,uptime_s,roll_deg,pitch_deg,rate_setpoint_dps,mode,rssi_dbm,tcp_clients,ble_on,heap_kb,loop_us,firmware
2026-11-27 20:30:07.353,TLM,1,1,0,1,1,1000,1500,1000,1500,0.0,0.0,0,1,1.5,0.5,0.0,0,-58,0,1,142,4000,0.3.0
2026-11-27 20:30:07.402,HB,1,1,0,1,1,1000,1500,1000,1500,0.0,0.0,0,1,1.5,0.5,0.0,0,-58,0,1,142,4000,0.3.0
```

> `proto` 列记录的是握手协议版本（`$HB`/`$READY` 的 1），不是 `$TLM` 里的 2。

用 pandas 分析：

```python
import pandas as pd
df = pd.read_csv("tlm.csv")
print(df[df.frame == "TLM"][["timestamp", "roll_deg", "pitch_deg", "rssi_dbm"]].describe())
```

## 模拟设备 / 无硬件验证

`mock_device.py` 用纯 Python 模拟一块跑着固件的板子，实现了**同样的命令、参数表（33 项，
同样的上下限）、Flash 保存/上电载入、心跳超时**，另外还有：

- 新增命令 `net / wifi / ble / telem / udpb / tlm`；
- 按 `telemhz`（默认 20Hz）**主动推送 `$TLM`**（进入调参模式后才推，退出就停）；
- `$TLM` 里 rssi/heap/loop/roll/pitch 给的是随姿态变化、但稳定的合理假值；
- `net` 回 `$NET` 帧；
- **可选的本地 TCP 服务器模式**（标准库 socket + threading），把同一套命令处理接到
  socket 上，用 `python mock_device.py --tcp 5765` 启动，方便在没有硬件时测 TCP 传输。
  被 import 时不会启动任何线程或端口。

`--mock`（GUI/CLI）走的是进程内 `MockSerial`，不占端口。两种用法协议完全一致。

```bash
python gui.py --mock
python cli.py --mock
python mock_device.py --tcp 5765                 # 终端 A
python cli.py --tcp 127.0.0.1:5765 --monitor     # 终端 B：看 20Hz 遥测
python cli.py --tcp 127.0.0.1:5765 --dump        # 终端 B：读一遍参数
```

## 自测

```bash
D:/Anaconda/python.exe host/selftest.py     # Windows（任意 Python 3.8+ 均可）
python host/selftest.py                     # Linux/macOS
```

`selftest.py` 目前 **94 项检查**，全部不需要硬件，也不需要 `pyserial`/`bleak`
（缺依赖的降级路径本身也是被测项）。覆盖：

1. 协议 / 调参模式 / 参数读写 / 限幅 / 台架直驱 / stop
2. 调参模式进入、退出、心跳超时
3. 板载 Flash 掉电保存 + 上电恢复 + 参数表文件导出/写回
4. `$TLM` 解析：字段齐全、×10 换算、未知 key 忽略、缺 key 保留旧值、刷新 `link_ok`
5. `$NET` 解析（8 字段，ssid 在最后）
6. 新增命令 `net/wifi/ble/telem/udpb/tlm` 与 `telemhz` 参数
7. TCP 传输：进程内 mock TCP 服务器（127.0.0.1 随机端口）跑 hello/dump/set/遥测推送/
   设备掉线后 `link_ok=False`
8. UDP 只监听：外部发一帧 `$TLM` 能收到并解析；`send()` 返回 False、`request()` 抛 `LinkError`
9. CSV：表头、行数、列对齐、追加不重复表头
10. 无 bleak 时 `connect_ble` 立即抛 `LinkError`（不会卡住）
11. GUI 冒烟：构建窗口、轮询遥测、曲线含 roll/pitch、暂停/继续、记录 CSV

退出码 0 表示全部通过；GUI 若因环境无法创建窗口（比如无显示服务）会打印 `SKIP` 而非失败。

## 与 STM32 版地面站的差异

| 方面 | STM32 版 | 本版（ESP32） |
| --- | --- | --- |
| 链路 | 只有串口 | 串口 + WiFi(TCP) + BLE + UDP 只监听 |
| 遥测帧 | `$HB`（15 字段） | `$HB` 原样保留 + `$TLM`（含 roll/pitch/RSSI/堆/控制周期等）+ `$NET` |
| 参数表 | 32 项 | 33 项（新增 `telemhz`） |
| 参数表文件格式 | `STM32BoatControl.params` v1 | **不变**，双向互通 |
| GUI 链路栏 | 端口下拉 + 刷新 | 加链路类型下拉与 TCP/BLE/UDP 地址输入 |
| GUI 右栏 | 实时状态 + 曲线 + 台架 | 增加「遥测」分组、roll/pitch 曲线、曲线暂停、CSV 记录、WiFi 对话框 |
| CLI | 串口 + `--mock` + Flash/参数表动作 | 增加 `--tcp/--ble/--udp/--monitor/--csv`；默认行为不变 |
| 模拟设备 | 进程内 `MockSerial` | 同一套逻辑 + 新命令 + `$TLM` 推送 + `--tcp` 服务器模式 |
| 自测 | 40 项 | 94 项（含 TCP/UDP/遥测/CSV/BLE 降级） |
| 依赖 | pyserial（必需） | pyserial、bleak 均为**可选**，缺失时优雅降级并提示 `pip install` |

向后兼容性：

- 新固件 + 旧版地面站：旧版只认 `$HB`，新增的 `$TLM`/`$NET` 会被当成未知行忽略，照常工作。
- 旧固件 + 本版地面站：只收到 `$HB`，遥测面板显示"—"，串口/CLI 原有功能完全不受影响。

## 常见问题

| 现象 | 原因 / 处理 |
| --- | --- |
| `pyserial 未安装或未指定串口：pip install pyserial` | 串口链路需要 pyserial；用 `--tcp`/`--udp` 则不需要 |
| `BLE 需要 bleak：pip install bleak` | BLE 链路需要 bleak；无网环境可先用 TCP/UDP |
| `UDP 链路为只读（仅监听遥测），不能发送命令` | 设计如此：UDP 只用于"只看不控"，控制请用串口/TCP/BLE |
| TCP 连不上 `192.168.4.1:5765` | 确认电脑连的是设备热点、设备已 `wifi on`、端口是 `net` 报的 port |
| `net` 没有 `$NET` 应答 | 固件太旧（没有 `net` 命令），用 `$HB`/串口继续调参即可 |
| CSV 里遥测列全是 0 / 没有 TLM 行 | 设备只回了 `$HB`：串口默认不订阅周期遥测（先 `telem 20`），或 `telemhz=0`，或固件太旧不支持 `$TLM` |
