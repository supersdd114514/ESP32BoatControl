"""
gui.py — ESP32BoatControl 上位机「前端」（tkinter，零额外依赖）。

运行::

    python host/gui.py                 # 有硬件时（默认串口）
    python host/gui.py --mock          # 没有硬件时，用模拟设备演示

界面分区
--------
* 顶部  链路：链路类型（串口 / WiFi(TCP) / BLE / UDP 仅监听）+ 对应地址输入、
        连接按钮、调参模式状态
* 左侧  参数：控制模式、内环/外环 PID、控制律、接收机/执行器标定、安全参数
* 右侧  实时状态、遥测（$TLM）、角速度/航向/姿态曲线、IMU 管理、台架调试
* 底部  操作按钮与收发日志

多 IMU（带 `$IMU` 帧的固件）
--------------------
右侧「IMU」分组管理多传感器与融合方式：列表来自 `$IMU` 帧，支持重新扫描、
自动检测、手工添加（i2c/spi + 地址/CS + 型号）、删除，以及融合方式下拉
（写参数 `fuse`）。遥测分组额外显示「IMU 数量 / 融合方式」，数据来自 `$TLM`
的 `imus/fuse/kf`。所有操作都在后台线程里发命令，主循环只负责重画。

说明：设备是"即插即调"——本界面连上后会自动周期发心跳(hb)进入并保持调参模式；
界面关掉/拔线超过 1s，设备自动退出调参模式并把输出收回安全态。
ESP32 版固件额外推送 `$TLM` 扩展遥测（roll/pitch、RSSI、堆内存、控制周期等），
本界面把它们显示在「遥测」分组里，并支持 CSV 记录。
"""

from __future__ import annotations

import queue
import sys
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import filedialog, messagebox, scrolledtext, ttk

from boatlink import (
    DEFAULT_TCP_PORT,
    DEFAULT_UDP_PORT,
    FUSE_MODE_SHORT,
    IMU_BUSES,
    IMU_TYPES,
    LINK_KIND_NAMES,
    MODE_NAMES,
    STATE_NAMES,
    BoatLink,
    DeviceState,
    LinkError,
    TelemetryRecorder,
    imu_sensor_text,
    normalize_imu_pin,
    parse_host_port,
)

#: 参数面板分组：(分组标题, [(参数名, 显示名)])
PARAM_GROUPS = [
    ("控制律", [
        ("maxrate", "摇杆满舵角速度 (dps)"),
        ("ff", "摇杆前馈系数"),
        ("trim", "舵中位微调 (us)"),
        ("deadband", "舵中位死区 (us)"),
    ]),
    ("内环 · 角速度 PID", [
        ("kp", "kp  (us / dps)"),
        ("ki", "ki"),
        ("kd", "kd"),
        ("kimin", "积分下限 (us)"),
        ("kimax", "积分上限 (us)"),
        ("klpf", "微分低通 (Hz)"),
    ]),
    ("外环 · 航向角 PID", [
        ("akp", "akp (dps / deg)"),
        ("aki", "aki"),
        ("akd", "akd"),
        ("akimin", "积分下限 (dps)"),
        ("akimax", "积分上限 (dps)"),
        ("aklpf", "微分低通 (Hz)"),
    ]),
    ("MPU6050 读数处理", [
        ("imulpf", "软件低通 (Hz, 0=关闭)"),
        ("imudz", "陀螺死区 (°/s)"),
    ]),
    ("接收机标定", [
        ("rcmin", "油门最小 (us)"),
        ("rcmax", "油门最大 (us)"),
        ("rcmid", "舵中位 (us)"),
        ("rchalf", "舵半行程 (us)"),
    ]),
    ("执行器标定", [
        ("idle", "油门怠速 (us)"),
        ("thrmax", "油门最大 (us)"),
        ("rudmid", "舵中位 (us)"),
        ("rudhalf", "舵半行程 (us)"),
    ]),
    ("安全", [
        ("armus", "解锁油门上限 (us)"),
        ("armms", "解锁保持时间 (ms)"),
        ("fsms", "接收机丢失判定 (ms)"),
        ("autosave", "改参数自动存Flash (0/1)"),
    ]),
    ("遥测", [
        ("telemhz", "主动推送频率 (Hz, 0=关闭)"),
    ]),
]

#: 链路类型下拉框：(显示名, 内部 key)
LINK_KIND_CHOICES = [
    ("串口", "serial"),
    ("WiFi(TCP)", "tcp"),
    ("BLE", "ble"),
    ("UDP(仅监听)", "udp"),
]
LINK_KIND_BY_LABEL = {label: key for label, key in LINK_KIND_CHOICES}
LINK_KIND_LABEL_BY_KEY = {key: label for label, key in LINK_KIND_CHOICES}

#: 融合方式下拉：(显示文字, 参数 fuse 的取值)。文字与协议文档第 8 节一致
FUSE_CHOICES = [
    ("0 互补滤波", 0),
    ("1 自动(≥2 用卡尔曼)", 1),
    ("2 强制卡尔曼", 2),
]
FUSE_VALUE_BY_LABEL = {label: value for label, value in FUSE_CHOICES}
FUSE_LABEL_BY_VALUE = {value: label for label, value in FUSE_CHOICES}

#: 曲线窗口与量程
PLOT_WINDOW_S = 10.0
PLOT_GYRO_LIMIT = 300.0
PLOT_YAW_LIMIT = 180.0
PLOT_ATT_LIMIT = 45.0
#: 曲线颜色（深色画布上区分度足够）
COLOR_GYRO = "#4fc3f7"
COLOR_YAW = "#ffb74d"
COLOR_ROLL = "#81c784"
COLOR_PITCH = "#ba68c8"


class TuneApp:
    def __init__(self, root: tk.Tk, link: BoatLink | None = None) -> None:
        self.root = root
        self.root.title("ESP32BoatControl 气垫船调参上位机")
        # 右栏多了「IMU」分组后内容 taller：900 的高度刚好放下 实时状态/遥测/曲线+IMU/台架，
        # 不留滚动条（右栏没有滚动容器，靠窗口高度保证不裁切）。
        self.root.geometry("1240x900")
        self.root.minsize(1040, 720)

        self._state_q: "queue.Queue[DeviceState]" = queue.Queue()
        self._log_q: "queue.Queue[str]" = queue.Queue()
        self.link = link if link is not None else BoatLink()
        # 注入的 link（测试/演示）也要把回调接到本界面的队列上
        self.link.set_callbacks(self._state_q.put, self._log_q.put)

        self.param_vars: dict[str, tk.StringVar] = {}
        self.param_cache: dict[str, float] = {}
        self.device_state: DeviceState | None = None
        self._flash_info: dict = {}
        # (时间, 角速度, 航向, roll, pitch)；roll/pitch 只有 $TLM 才有，缺省 None
        self._plot_data: deque = deque(maxlen=1200)
        self._plot_paused = False
        self.rudinv_var = tk.BooleanVar(value=False)
        self._rudinv_suppress = False
        self._bench_on = False
        self._bench_last_send = 0.0
        self._suppress_mode_event = False
        self._closing = False
        # 遥测相关
        self.telem_vars: dict[str, tk.StringVar] = {}
        self.telem_hz_var = tk.StringVar(value="20")
        self.udpb_var = tk.BooleanVar(value=False)
        self.recorder = TelemetryRecorder()
        self.btn_record: ttk.Button | None = None
        self._last_tlm_mono = 0.0
        # 连上 3s 还没见到 $TLM 时提示一次"怎么开遥测"（串口默认不订阅周期推送）
        self._connected_at = 0.0
        self._telem_hint_done = False
        # IMU 分组：下拉/输入框的变量在 _build_imu_panel 里创建，这里只放状态
        self._imu_loaded = False          # 是否已经成功读过一次 $IMU
        self._imu_fuse_suppress = False   # 程序化改下拉时别触发 set_param

        self._build_ui()
        self._refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(50, self._poll)

    # ================================================================== 界面
    def _build_ui(self) -> None:
        self._build_link_bar()

        paned = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 4))

        self._build_param_panel(paned)
        self._build_right_panel(paned)

        self._build_bottom_bar()

    # ---------------------------------------------------------------- 链路栏
    def _build_link_bar(self) -> None:
        frame = ttk.LabelFrame(self.root, text="链路")
        frame.pack(fill=tk.X, padx=8, pady=8)

        ttk.Label(frame, text="链路类型:").pack(side=tk.LEFT, padx=(8, 2), pady=6)
        self.link_kind_var = tk.StringVar(value=LINK_KIND_LABEL_BY_KEY["serial"])
        self.link_kind_box = ttk.Combobox(
            frame, textvariable=self.link_kind_var, width=13, state="readonly",
            values=[label for label, _key in LINK_KIND_CHOICES],
        )
        self.link_kind_box.pack(side=tk.LEFT, padx=2)
        self.link_kind_box.bind("<<ComboboxSelected>>", lambda _e: self._on_link_kind_changed())

        # 三种链路的地址输入放在同一个容器里，按选择切换显示（不改变整体布局）
        self._addr_frame = ttk.Frame(frame)
        self._addr_frame.pack(side=tk.LEFT, padx=(4, 0))

        # 串口：端口下拉 + 刷新
        self._serial_frame = ttk.Frame(self._addr_frame)
        ttk.Label(self._serial_frame, text="串口:").pack(side=tk.LEFT, padx=(4, 2))
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(self._serial_frame, textvariable=self.port_var, width=24, state="readonly")
        self.port_box.pack(side=tk.LEFT, padx=2)
        ttk.Button(self._serial_frame, text="刷新", width=6, command=self._refresh_ports).pack(side=tk.LEFT, padx=4)

        # WiFi(TCP)：host:port
        self._tcp_frame = ttk.Frame(self._addr_frame)
        ttk.Label(self._tcp_frame, text="主机:端口").pack(side=tk.LEFT, padx=(4, 2))
        self.tcp_addr_var = tk.StringVar(value=f"192.168.4.1:{DEFAULT_TCP_PORT}")
        self.tcp_entry = ttk.Entry(self._tcp_frame, textvariable=self.tcp_addr_var, width=24)
        self.tcp_entry.pack(side=tk.LEFT, padx=2)

        # BLE：设备名
        self._ble_frame = ttk.Frame(self._addr_frame)
        ttk.Label(self._ble_frame, text="设备名").pack(side=tk.LEFT, padx=(4, 2))
        self.ble_name_var = tk.StringVar(value="ESP32BoatControl")
        self.ble_entry = ttk.Entry(self._ble_frame, textvariable=self.ble_name_var, width=24)
        self.ble_entry.pack(side=tk.LEFT, padx=2)

        # UDP：本地监听端口
        self._udp_frame = ttk.Frame(self._addr_frame)
        ttk.Label(self._udp_frame, text="本地端口").pack(side=tk.LEFT, padx=(4, 2))
        self.udp_port_var = tk.StringVar(value=str(DEFAULT_UDP_PORT))
        self.udp_entry = ttk.Entry(self._udp_frame, textvariable=self.udp_port_var, width=8)
        self.udp_entry.pack(side=tk.LEFT, padx=2)
        ttk.Label(self._udp_frame, text="（只收不发）", foreground="#777").pack(side=tk.LEFT, padx=4)

        self.btn_connect = ttk.Button(frame, text="连接", width=10, command=self._on_connect)
        self.btn_connect.pack(side=tk.LEFT, padx=(8, 4))

        self.var_link = tk.StringVar(value="未连接")
        self.lbl_link = tk.Label(frame, textvariable=self.var_link, fg="#a33", anchor="w")
        self.lbl_link.pack(side=tk.LEFT, padx=12)

        self.var_device = tk.StringVar(value="")
        ttk.Label(frame, textvariable=self.var_device, foreground="#555").pack(side=tk.RIGHT, padx=12)

        self._on_link_kind_changed(initial=True)

    def _on_link_kind_changed(self, initial: bool = False) -> None:
        """切换链路类型时只换地址输入那一小块，不影响其它控件的位置。"""
        for sub in (self._serial_frame, self._tcp_frame, self._ble_frame, self._udp_frame):
            sub.pack_forget()
        kind = self._selected_kind()
        mapping = {
            "serial": self._serial_frame,
            "tcp": self._tcp_frame,
            "ble": self._ble_frame,
            "udp": self._udp_frame,
        }
        mapping[kind].pack(side=tk.LEFT)
        if not initial and not self.link.connected:
            self._log(f"链路类型切换为: {LINK_KIND_NAMES.get(kind, kind)}")

    def _selected_kind(self) -> str:
        return LINK_KIND_BY_LABEL.get(self.link_kind_var.get(), "serial")

    # ---------------------------------------------------------------- 参数区
    def _build_param_panel(self, parent: ttk.PanedWindow) -> None:
        outer = ttk.LabelFrame(parent, text="参数（在线调参即时生效）")
        parent.add(outer, weight=0)

        canvas = tk.Canvas(outer, width=400, highlightthickness=0)
        scrollbar = ttk.Scrollbar(outer, orient=tk.VERTICAL, command=canvas.yview)
        canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        inner = ttk.Frame(canvas, padding=6)
        canvas.create_window((0, 0), window=inner, anchor="nw")
        inner.bind("<Configure>", lambda _e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Enter>", lambda _e: canvas.bind_all("<MouseWheel>", lambda e: canvas.yview_scroll(-1 * (e.delta // 120), "units")))
        canvas.bind("<Leave>", lambda _e: canvas.unbind_all("<MouseWheel>"))

        # 控制模式
        mode_frame = ttk.LabelFrame(inner, text="控制模式")
        mode_frame.pack(fill=tk.X, pady=(0, 6))
        self.mode_var = tk.StringVar(value="single")
        for value, text in (("single", "单环·角速度阻尼"), ("cascade", "串级·航向保持")):
            ttk.Radiobutton(
                mode_frame, text=text, value=value, variable=self.mode_var,
                command=self._on_mode_changed,
            ).pack(side=tk.LEFT, padx=6, pady=2)

        for title, items in PARAM_GROUPS:
            group = ttk.LabelFrame(inner, text=title)
            group.pack(fill=tk.X, pady=(0, 6))
            for row, (name, label) in enumerate(items):
                ttk.Label(group, text=label).grid(row=row, column=0, sticky="w", padx=6, pady=2)
                var = tk.StringVar(value="—")
                entry = ttk.Entry(group, textvariable=var, width=12, justify="right")
                entry.grid(row=row, column=1, sticky="e", padx=6, pady=2)
                self.param_vars[name] = var
            group.columnconfigure(1, weight=1)

        # 舵机方向：用勾选框（0/1 参数 rudinv），勾选即写入设备
        dir_frame = ttk.LabelFrame(inner, text="舵机方向")
        dir_frame.pack(fill=tk.X, pady=(0, 6))
        ttk.Checkbutton(dir_frame,
                        text="舵机反转（勾选=反向；输出绕中位镜像，掉电保存）",
                        variable=self.rudinv_var,
                        command=self._on_rudinv_toggle).pack(anchor="w", padx=6, pady=4)

        btns = ttk.Frame(inner)
        btns.pack(fill=tk.X, pady=(6, 2))
        ttk.Button(btns, text="读取设备参数", command=self._on_read_params).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(btns, text="写入改动", command=self._on_write_params).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(btns, text="恢复默认", command=self._on_restore_defaults).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        store = ttk.LabelFrame(inner, text="掉电保存 / 参数表文件")
        store.pack(fill=tk.X, pady=(4, 2))
        row1 = ttk.Frame(store)
        row1.pack(fill=tk.X, pady=(3, 0))
        ttk.Button(row1, text="保存到板载Flash", command=self._on_save_flash).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(row1, text="从板载Flash重载", command=self._on_load_flash).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        row2 = ttk.Frame(store)
        row2.pack(fill=tk.X, pady=(3, 3))
        ttk.Button(row2, text="保存参数表…", command=self._on_export_params).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(row2, text="从文件写入…", command=self._on_import_params).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        ttk.Separator(inner).pack(fill=tk.X, pady=6)
        tools = ttk.Frame(inner)
        tools.pack(fill=tk.X)
        ttk.Button(tools, text="陀螺校准(静止)", command=self._on_calibrate).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(tools, text="航向清零", command=self._on_zero_yaw).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(tools, text="软复位", command=self._on_reset).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

    # ---------------------------------------------------------------- 右侧
    def _build_right_panel(self, parent: ttk.PanedWindow) -> None:
        outer = ttk.Frame(parent)
        parent.add(outer, weight=1)

        # 实时状态
        state_frame = ttk.LabelFrame(outer, text="实时状态（来自 $HB 心跳应答）")
        state_frame.pack(fill=tk.X, padx=2, pady=(0, 4))
        self.state_vars: dict[str, tk.StringVar] = {}
        fields = [
            ("state", "控制状态"), ("armed", "解锁"), ("imu", "陀螺在线"), ("rc", "接收机"),
            ("rc_thr", "接收机油门"), ("rc_rud", "接收机方向舵"),
            ("out_thr", "输出油门"), ("out_rud", "输出方向舵"),
            ("yaw_rate", "偏航角速度"), ("yaw", "航向角"), ("pid", "PID 修正"), ("uptime", "运行时间"),
        ]
        for index, (key, label) in enumerate(fields):
            row, col = divmod(index, 4)
            ttk.Label(state_frame, text=label + ":").grid(row=row, column=col * 2, sticky="e", padx=(10, 2), pady=3)
            var = tk.StringVar(value="—")
            ttk.Label(state_frame, textvariable=var, width=12, anchor="w").grid(
                row=row, column=col * 2 + 1, sticky="w", padx=(0, 6), pady=3)
            self.state_vars[key] = var

        # 遥测（$TLM 扩展帧）
        self._build_telemetry_panel(outer)

        # 曲线 + IMU 分组左右并排：曲线吃掉剩余宽度，IMU 列表宽度稳定。
        # 为什么并排而不是上下堆：右栏纵向已经有 实时状态 / 遥测 / 台架 三块，
        # 再往下塞一个 IMU 分组会把窗口撑高（右栏没有滚动容器），横向反而有富余。
        middle = ttk.Frame(outer)
        middle.pack(fill=tk.BOTH, expand=True, padx=2, pady=4)

        plot_frame = ttk.LabelFrame(middle, text="角速度 / 航向 / 姿态（最近 10s）")
        plot_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 4))
        self.plot = tk.Canvas(plot_frame, height=150, background="#101418", highlightthickness=0)
        self.plot.pack(fill=tk.BOTH, expand=True, padx=4, pady=(4, 0))
        plot_bar = ttk.Frame(plot_frame)
        plot_bar.pack(fill=tk.X, padx=4, pady=(0, 4))
        self.btn_plot_pause = ttk.Button(plot_bar, text="暂停曲线", width=10, command=self._on_toggle_plot_pause)
        self.btn_plot_pause.pack(side=tk.RIGHT)
        ttk.Label(plot_bar, text="蓝=角速度  橙=航向  绿=roll  紫=pitch",
                  foreground="#666").pack(side=tk.LEFT)

        self._build_imu_panel(middle)

        # 台架调试
        bench_frame = ttk.LabelFrame(outer, text="台架调试（会绕过接收机和 PID，拆桨后再用！）")
        bench_frame.pack(fill=tk.X, padx=2, pady=(4, 2))

        self.bench_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(bench_frame, text="台架模式 bench", variable=self.bench_var,
                        command=self._on_bench_toggle).grid(row=0, column=0, sticky="w", padx=8, pady=4)

        ttk.Label(bench_frame, text="油门 (us)").grid(row=1, column=0, sticky="e", padx=6)
        self.thr_var = tk.IntVar(value=1000)
        self.thr_scale = ttk.Scale(bench_frame, from_=1000, to=2000, orient=tk.HORIZONTAL,
                                   variable=self.thr_var, command=self._on_bench_slider, length=280)
        self.thr_scale.grid(row=1, column=1, sticky="we", padx=4)
        self.thr_label = ttk.Label(bench_frame, text="1000")
        self.thr_label.grid(row=1, column=2, padx=6)

        ttk.Label(bench_frame, text="方向舵 (us)").grid(row=2, column=0, sticky="e", padx=6)
        self.rud_var = tk.IntVar(value=1500)
        self.rud_scale = ttk.Scale(bench_frame, from_=1000, to=2000, orient=tk.HORIZONTAL,
                                   variable=self.rud_var, command=self._on_bench_slider, length=280)
        self.rud_scale.grid(row=2, column=1, sticky="we", padx=4)
        self.rud_label = ttk.Label(bench_frame, text="1500")
        self.rud_label.grid(row=2, column=2, padx=6)

        ttk.Button(bench_frame, text="立即回安全态 (stop)", command=self._on_stop).grid(
            row=0, column=1, columnspan=2, sticky="e", padx=6, pady=4)
        bench_frame.columnconfigure(1, weight=1)
        self._set_bench_widgets(False)

    def _build_telemetry_panel(self, outer: ttk.Frame) -> None:
        """遥测分组：$TLM 的扩展字段 + 频率/UDP/WiFi/记录 控制。

        数据只从 `$TLM` 来；如果设备只回 `$HB`（旧固件），所有值显示 "—"。
        """
        frame = ttk.LabelFrame(outer, text="遥测（来自 $TLM 扩展帧）")
        frame.pack(fill=tk.X, padx=2, pady=(0, 4))

        fields = [
            ("link", "链路类型"), ("loop", "控制周期"),
            ("heap", "堆内存"), ("rssi", "RSSI"),
            ("clients", "TCP 客户端"), ("ble", "BLE"),
            ("fw", "固件版本"), ("mode", "控制模式"),
            ("att", "roll / pitch"), ("sp", "目标角速度"),
            # 多 IMU：来自 $TLM 末尾的 imus/fuse/kf（旧固件没有这三个 key 时显示 "—"）
            ("imu_count", "IMU 数量"), ("fuse", "融合方式"),
        ]
        for index, (key, label) in enumerate(fields):
            row, col = divmod(index, 2)  # 每行两组，字段数变了自动多一行
            ttk.Label(frame, text=label + ":").grid(row=row, column=col * 2, sticky="e", padx=(10, 2), pady=2)
            var = tk.StringVar(value="—")
            ttk.Label(frame, textvariable=var, width=18, anchor="w").grid(
                row=row, column=col * 2 + 1, sticky="w", padx=(0, 10), pady=2)
            self.telem_vars[key] = var

        # 控制行必须跟在字段行后面：写死 row=5/6 会在字段增减时压住数据行
        base_row = (len(fields) + 1) // 2

        ctrl1 = ttk.Frame(frame)
        ctrl1.grid(row=base_row, column=0, columnspan=4, sticky="we", padx=6, pady=(6, 2))
        ttk.Label(ctrl1, text="遥测频率 (Hz):").pack(side=tk.LEFT)
        self.telem_hz_spin = ttk.Spinbox(
            ctrl1, from_=1, to=50, width=5, textvariable=self.telem_hz_var,
        )
        self.telem_hz_spin.pack(side=tk.LEFT, padx=4)
        ttk.Button(ctrl1, text="应用", width=6, command=self._on_apply_telem_hz).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Checkbutton(ctrl1, text="UDP 广播", variable=self.udpb_var,
                        command=self._on_udpb_toggle).pack(side=tk.LEFT)

        ctrl2 = ttk.Frame(frame)
        ctrl2.grid(row=base_row + 1, column=0, columnspan=4, sticky="we", padx=6, pady=(0, 4))
        ttk.Button(ctrl2, text="WiFi 配置…", command=self._on_wifi_dialog).pack(side=tk.LEFT)
        self.btn_record = ttk.Button(ctrl2, text="记录遥测", command=self._on_toggle_record)
        self.btn_record.pack(side=tk.LEFT, padx=6)

    def _build_imu_panel(self, parent: ttk.Frame) -> None:
        """「IMU」分组：槽位列表 + 重新扫描/自动检测/删除 + 手工添加 + 融合方式。

        数据来源是 `$IMU` 帧（`link.imu`），不是 `$TLM` 的摘要：摘要只有数量，
        而这里要显示每个槽位的型号/总线/地址与好坏。命令都在后台线程里发，
        结果通过 `root.after(0, ...)` 回到主线程刷新控件（tkinter 非线程安全）。
        """
        frame = ttk.LabelFrame(parent, text="IMU（多传感器 / 融合）")
        frame.pack(side=tk.RIGHT, fill=tk.BOTH, padx=(4, 0))

        list_frame = ttk.Frame(frame)
        list_frame.pack(fill=tk.BOTH, expand=True, padx=6, pady=(6, 2))
        self.imu_list = tk.Listbox(
            list_frame, height=5, width=34, exportselection=False,
            activestyle="none", font=("Consolas", 10),
        )
        imu_scroll = ttk.Scrollbar(list_frame, orient=tk.VERTICAL, command=self.imu_list.yview)
        self.imu_list.configure(yscrollcommand=imu_scroll.set)
        self.imu_list.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        imu_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        buttons = ttk.Frame(frame)
        buttons.pack(fill=tk.X, padx=6, pady=2)
        self.btn_imu_scan = ttk.Button(buttons, text="重新扫描", command=self._on_imu_scan)
        self.btn_imu_scan.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        self.btn_imu_auto = ttk.Button(buttons, text="自动检测", command=self._on_imu_auto)
        self.btn_imu_auto.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        self.btn_imu_del = ttk.Button(buttons, text="删除选中", command=self._on_imu_del)
        self.btn_imu_del.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        add_row = ttk.Frame(frame)
        add_row.pack(fill=tk.X, padx=6, pady=(4, 2))
        ttk.Label(add_row, text="添加:").pack(side=tk.LEFT)
        self.imu_bus_var = tk.StringVar(value=IMU_BUSES[0])
        self.imu_bus_box = ttk.Combobox(
            add_row, textvariable=self.imu_bus_var, width=5, state="readonly",
            values=list(IMU_BUSES),
        )
        self.imu_bus_box.pack(side=tk.LEFT, padx=2)
        self.imu_pin_var = tk.StringVar(value="68")
        self.imu_pin_entry = ttk.Entry(add_row, textvariable=self.imu_pin_var, width=6)
        self.imu_pin_entry.pack(side=tk.LEFT, padx=2)
        self.imu_type_var = tk.StringVar(value=IMU_TYPES[0])
        self.imu_type_box = ttk.Combobox(
            add_row, textvariable=self.imu_type_var, width=11, state="readonly",
            values=list(IMU_TYPES),
        )
        self.imu_type_box.pack(side=tk.LEFT, padx=2)
        self.btn_imu_add = ttk.Button(add_row, text="添加", width=5, command=self._on_imu_add)
        self.btn_imu_add.pack(side=tk.LEFT, padx=2)

        fuse_row = ttk.Frame(frame)
        fuse_row.pack(fill=tk.X, padx=6, pady=(4, 0))
        ttk.Label(fuse_row, text="融合方式:").pack(side=tk.LEFT)
        self.imu_fuse_var = tk.StringVar(value=FUSE_LABEL_BY_VALUE[1])
        self.imu_fuse_box = ttk.Combobox(
            fuse_row, textvariable=self.imu_fuse_var, width=19, state="readonly",
            values=[label for label, _value in FUSE_CHOICES],
        )
        self.imu_fuse_box.pack(side=tk.LEFT, padx=4)
        self.imu_fuse_box.bind("<<ComboboxSelected>>", lambda _e: self._on_imu_fuse_changed())

        self.imu_status_var = tk.StringVar(value="未连接：先连接设备再管理 IMU")
        ttk.Label(frame, textvariable=self.imu_status_var, foreground="#555").pack(
            anchor="w", padx=8, pady=(2, 6))

        # 没有链路时一律禁用：与「连接」按钮的状态联动，见 _set_connected_ui
        self._set_imu_widgets(False)

    # ---------------------------------------------------------------- 底栏
    def _build_bottom_bar(self) -> None:
        frame = ttk.Frame(self.root)
        frame.pack(fill=tk.BOTH, padx=8, pady=(0, 8))
        self.log_text = scrolledtext.ScrolledText(frame, height=7, state=tk.DISABLED, font=("Consolas", 9))
        self.log_text.pack(fill=tk.BOTH, expand=True)

    # ================================================================== 端口
    def _refresh_ports(self) -> None:
        ports = BoatLink.list_ports()
        values = [f"{device}  ({description})" for device, description in ports]
        self.port_box["values"] = values
        if values and not self.port_var.get():
            self.port_box.current(0)

    def _selected_port(self) -> str:
        text = self.port_var.get().strip()
        return text.split()[0] if text else ""

    # ================================================================== 连接
    def _on_connect(self) -> None:
        if self.link.connected:
            self.link.disconnect()
            self._set_connected_ui(False)
            return

        kind = self._selected_kind()
        try:
            if kind == "serial":
                port = self._selected_port()
                if not port:
                    messagebox.showwarning("提示", "请选择串口（或先点『刷新』）")
                    return
                self.link.connect(port)
                description = f"串口 {port}"
            elif kind == "tcp":
                host, port = parse_host_port(self.tcp_addr_var.get().strip(), DEFAULT_TCP_PORT)
                self.link.connect_tcp(host, port)
                description = f"TCP {host}:{port}"
            elif kind == "ble":
                name = self.ble_name_var.get().strip() or "ESP32BoatControl"
                self.link.connect_ble(name)
                description = f"BLE {name}"
            else:
                port = int(self.udp_port_var.get().strip() or DEFAULT_UDP_PORT)
                self.link.connect_udp(port)
                description = f"UDP 端口 {port}"
        except Exception as exc:  # noqa: BLE001 - 连接异常种类多（无依赖/无设备/端口占用）
            messagebox.showerror("连接失败", str(exc))
            return

        self._set_connected_ui(True)
        self._connected_at = time.monotonic()
        self._telem_hint_done = False
        self._log(f"已连接 {description}，正在握手…")
        if kind == "udp":
            # UDP 只读：发不了 hello/dump，只能被动等设备广播
            self._log("UDP 为只读链路（仅接收遥测广播），不会发送任何命令")
        else:
            threading.Thread(target=self._handshake_worker, daemon=True).start()

    def _handshake_worker(self) -> None:
        """后台握手：先发 hello 进入调参模式，再读一遍参数与 Flash 存储状态。"""
        try:
            self.link.hello()
            params = self.link.dump_params()
            try:
                self._flash_info = self.link.flash_info()
            except Exception:  # noqa: BLE001 - 老固件可能没有 flash 命令
                self._flash_info = {}
            self.root.after(0, lambda: self._apply_params_to_ui(params))
            self.root.after(0, self._refresh_device_label)
            self.root.after(0, lambda: self._log(f"握手完成: proto={self.link.proto}, fw={self.link.firmware}"))
            # 多 IMU：握手完顺带读一次传感器列表（旧固件没有 imu 命令，失败不影响其它功能）
            try:
                self.link.imu_info()
                self.root.after(0, lambda: self._apply_imu_state("IMU 状态已读取"))
            except Exception as exc:  # noqa: BLE001
                self.root.after(
                    0, lambda e=exc: self._log(f"IMU 状态读取失败（固件可能还不支持多 IMU）: {e}"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda e=exc: self._log(f"握手失败: {e}"))

    def _set_connected_ui(self, connected: bool) -> None:
        self.btn_connect.configure(text="断开" if connected else "连接")
        self.port_box.configure(state=tk.DISABLED if connected else "readonly")
        self.link_kind_box.configure(state=tk.DISABLED if connected else "readonly")
        entry_state = tk.DISABLED if connected else tk.NORMAL
        for entry in (self.tcp_entry, self.ble_entry, self.udp_entry):
            entry.configure(state=entry_state)
        # IMU 操作要发命令：未连接或 UDP 只读链路都禁用（和 _require_link 的判定一致）
        self._set_imu_widgets(connected and not self.link.readonly)
        if not connected:
            self.var_link.set("未连接")
            self.var_device.set("")
            self._flash_info = {}
            self.bench_var.set(False)
            self._bench_on = False
            self._set_bench_widgets(False)
            # 断开后旧的传感器列表没有意义，清掉避免误以为还在线
            self._imu_loaded = False
            self.imu_list.delete(0, tk.END)
            self.imu_status_var.set("未连接：先连接设备再管理 IMU")

    # ================================================================== 轮询
    def _poll(self) -> None:
        if self._closing:
            return

        # 注意：这里要**逐帧**处理，不能只保留最后一帧——CSV 记录要求每帧都落盘
        while True:
            try:
                state = self._state_q.get_nowait()
            except queue.Empty:
                break
            self._on_state_frame(state)

        while True:
            try:
                message = self._log_q.get_nowait()
            except queue.Empty:
                break
            self._log(message)

        self._update_link_label()
        self._maybe_hint_telem()
        self._draw_plot()
        self.root.after(50, self._poll)

    def _maybe_hint_telem(self) -> None:
        """连上 3s 仍没见到 $TLM 时提示一次怎么开遥测。

        为什么需要：ESP32 固件**串口默认不订阅周期性遥测**（避免刷屏），要显式
        `telem <hz>` 才开始推；TCP/BLE 默认订阅。用户看到遥测面板全是"—"时，
        这条日志能直接告诉他下一步做什么，而不是以为功能坏了。
        """
        if self._telem_hint_done or not self.link.connected or self._connected_at <= 0:
            return
        if time.monotonic() - self._connected_at < 3.0:
            return
        if self.device_state is not None and self.device_state.has_tlm:
            self._telem_hint_done = True
            return
        self._telem_hint_done = True
        if self.link.link_kind == "serial":
            self._log("提示：串口默认不订阅周期性 $TLM；在「遥测」分组把频率设为 20 并点『应用』"
                      "（或直接发 telem 20）就能看到遥测")
        else:
            self._log("提示：还没收到 $TLM；请在「遥测」分组点『应用』或发 telem 20")

    def _on_state_frame(self, state: DeviceState) -> None:
        """收到一帧 $HB / $TLM：更新界面、追加曲线、必要时写 CSV。"""
        self.device_state = state
        self._update_state_labels(state)
        if not self._plot_paused:
            # 只有 $TLM 才带姿态；$HB 帧的 roll/pitch 记 None，画图时断开线段
            if state.frame == "TLM" and state.has_tlm:
                self._plot_data.append(
                    (time.monotonic(), state.yaw_rate_dps, state.yaw_deg, state.roll_deg, state.pitch_deg)
                )
            else:
                self._plot_data.append(
                    (time.monotonic(), state.yaw_rate_dps, state.yaw_deg, None, None)
                )
        if self.recorder.active:
            self.recorder.write(state)

    def _update_link_label(self) -> None:
        if not self.link.connected:
            self.var_link.set("未连接")
            self.lbl_link.configure(fg="#a33")
            self.telem_vars["link"].set("—")
            return
        self.telem_vars["link"].set(LINK_KIND_NAMES.get(self.link.link_kind, "—"))
        if self.link.link_kind == "udp":
            # UDP 是只读广播链路，谈不上"调参模式"，单独给一句更准确的状态
            if self.link.link_ok:
                self.var_link.set("遥测接收中（UDP 只读链路）")
                self.lbl_link.configure(fg="#1a7f37")
            else:
                self.var_link.set("已绑定 UDP 端口，等待设备广播…")
                self.lbl_link.configure(fg="#b26a00")
            return
        if self.link.link_ok:
            if self.link.tuning:
                self.var_link.set("调参模式：在线（心跳正常）")
                self.lbl_link.configure(fg="#1a7f37")
            else:
                self.var_link.set("已连接，但设备未进入调参模式")
                self.lbl_link.configure(fg="#b26a00")
        else:
            self.var_link.set("已连接，等待心跳/遥测应答（设备未进入调参模式）")
            self.lbl_link.configure(fg="#b26a00")

        if self.link.proto:
            self._refresh_device_label()

    def _refresh_device_label(self) -> None:
        """右上角设备信息：协议/固件/参数个数/掉电保存状态。"""
        if not self.link.proto and not self.link.firmware:
            self.var_device.set("")
            return
        if self._flash_info.get("stored"):
            flash = "已保存"
        else:
            flash = "未保存"
        self.var_device.set(
            f"proto={self.link.proto}   fw={self.link.firmware}   "
            f"params={self.link.param_count}   flash={flash}"
        )

    # ================================================================== 状态
    def _update_state_labels(self, state: DeviceState) -> None:
        self.state_vars["state"].set(STATE_NAMES.get(state.state, str(state.state)))
        self.state_vars["armed"].set("是" if state.armed else "否")
        self.state_vars["imu"].set("在线" if state.imu_ok else "离线")
        self.state_vars["rc"].set("有效" if state.rc_ok else "丢失")
        self.state_vars["rc_thr"].set(f"{state.rc_thr_us} us")
        self.state_vars["rc_rud"].set(f"{state.rc_rud_us} us")
        self.state_vars["out_thr"].set(f"{state.out_thr_us} us")
        self.state_vars["out_rud"].set(f"{state.out_rud_us} us")
        self.state_vars["yaw_rate"].set(f"{state.yaw_rate_dps:.1f} dps")
        self.state_vars["yaw"].set(f"{state.yaw_deg:.1f} °")
        self.state_vars["pid"].set(f"{state.pid_us} us")
        self.state_vars["uptime"].set(f"{state.uptime_s} s")
        self._update_telemetry_labels(state)
        # $TLM 每周期都刷新 imus/fuse/kf，所以 IMU 的"当前生效"状态行也在这里跟着走
        self._update_imu_status()

    def _update_telemetry_labels(self, state: DeviceState) -> None:
        """把 $TLM 字段写到遥测面板；只收到 $HB 时全部显示 "—"。"""
        if not state.has_tlm:
            for key in ("loop", "heap", "rssi", "clients", "ble", "fw", "mode", "att", "sp",
                        "imu_count", "fuse"):
                self.telem_vars[key].set("—")
            return
        self.telem_vars["loop"].set(f"{state.loop_us} µs")
        self.telem_vars["heap"].set(f"{state.heap_kb} KB")
        self.telem_vars["rssi"].set(f"{state.rssi_dbm} dBm" if state.rssi_dbm else "无 WiFi")
        self.telem_vars["clients"].set(str(state.tcp_clients))
        # 固件 $TLM 的 ble 字段是"BLE 是否已有连接"（不是开关），$NET 里才分开报
        self.telem_vars["ble"].set("已连接" if state.ble_on else "未连接")
        self.telem_vars["fw"].set(state.firmware or "—")
        self.telem_vars["mode"].set(
            "串级·航向保持" if state.mode == 1 else ("单环·角速度阻尼" if state.mode == 0 else f"?{state.mode}")
        )
        self.telem_vars["att"].set(f"{state.roll_deg:+.1f}° / {state.pitch_deg:+.1f}°")
        self.telem_vars["sp"].set(f"{state.rate_setpoint_dps:+.1f} dps")
        # 多 IMU：数量直接给个数；融合方式把"参数模式"和"本周期实际用没用卡尔曼"都显示出来
        self.telem_vars["imu_count"].set(f"{state.imu_count} 个")
        fuse_name = FUSE_MODE_SHORT.get(state.fuse_mode, f"?{state.fuse_mode}")
        self.telem_vars["fuse"].set(fuse_name + ("（卡尔曼）" if state.kf_active else "（互补）"))

    def _draw_plot(self) -> None:
        canvas = self.plot
        canvas.delete("all")
        width = max(canvas.winfo_width(), 200)
        height = max(canvas.winfo_height(), 100)
        mid = height / 2.0

        # 网格
        for index in range(1, 10):
            x = width * index / 10.0
            canvas.create_line(x, 0, x, height, fill="#1e2630")
        canvas.create_line(0, mid, width, mid, fill="#3a4a5a")

        if len(self._plot_data) < 2:
            canvas.create_text(10, 10, anchor="nw", fill="#8899aa",
                               text="等待心跳/遥测数据…（连接后自动发 hb）")
            return

        now = self._plot_data[-1][0]
        start = now - PLOT_WINDOW_S
        # 四条曲线：角速度/航向用各自量程，roll/pitch 共用姿态量程
        self._draw_series(canvas, start, width, mid, 1, PLOT_GYRO_LIMIT, COLOR_GYRO)
        self._draw_series(canvas, start, width, mid, 2, PLOT_YAW_LIMIT, COLOR_YAW)
        self._draw_series(canvas, start, width, mid, 3, PLOT_ATT_LIMIT, COLOR_ROLL)
        self._draw_series(canvas, start, width, mid, 4, PLOT_ATT_LIMIT, COLOR_PITCH)
        canvas.create_text(8, 8, anchor="nw", fill=COLOR_GYRO, text=f"角速度 ±{PLOT_GYRO_LIMIT:.0f}dps")
        canvas.create_text(8, 24, anchor="nw", fill=COLOR_YAW, text=f"航向 ±{PLOT_YAW_LIMIT:.0f}°")
        canvas.create_text(8, 40, anchor="nw", fill=COLOR_ROLL, text=f"roll/pitch ±{PLOT_ATT_LIMIT:.0f}°")

    def _draw_series(self, canvas, start: float, width: int, mid: float,
                     index: int, scale: float, color: str) -> None:
        """画一条曲线；数据点缺值（None）时断开成多段，避免拉出假直线。"""
        points: list[float] = []
        for row in self._plot_data:
            timestamp = row[0]
            if timestamp < start:
                continue
            value = row[index]
            if value is None:
                if len(points) >= 4:
                    canvas.create_line(*points, fill=color, width=2, smooth=True)
                points = []
                continue
            x = (timestamp - start) / PLOT_WINDOW_S * width
            y = mid - max(-1.0, min(1.0, value / scale)) * (mid - 12)
            points.extend((x, y))
        if len(points) >= 4:
            canvas.create_line(*points, fill=color, width=2, smooth=True)

    def _on_toggle_plot_pause(self) -> None:
        self._plot_paused = not self._plot_paused
        self.btn_plot_pause.configure(text="继续曲线" if self._plot_paused else "暂停曲线")

    # ================================================================== 参数
    def _apply_params_to_ui(self, params: dict) -> None:
        self.param_cache = dict(params)
        for name, var in self.param_vars.items():
            if name in params:
                value = params[name]
                text = str(int(value)) if float(value).is_integer() else f"{value:g}"
                var.set(text)
        mode = int(params.get("mode", 0))
        self._suppress_mode_event = True
        self.mode_var.set(MODE_NAMES.get(mode, "single"))
        self._suppress_mode_event = False

        self._rudinv_suppress = True
        self.rudinv_var.set(bool(int(params.get("rudinv", 0) or 0)))
        self._rudinv_suppress = False

        # 融合方式下拉跟着参数 fuse 走（0/1/2；假若不认识就退回自动）
        self._sync_imu_fuse_from_cache()

        # 遥测频率输入框跟着设备参数走（夹在 1..50，0 表示关闭）
        if "telemhz" in params:
            try:
                self.telem_hz_var.set(str(max(1, min(50, int(params["telemhz"])))))
            except (TypeError, ValueError):
                pass

        self._log(f"已读取 {len(params)} 个参数")

    def _on_read_params(self) -> None:
        if not self._require_link():
            return
        threading.Thread(target=self._read_params_worker, daemon=True).start()

    def _read_params_worker(self) -> None:
        try:
            params = self.link.dump_params()
            self.root.after(0, lambda: self._apply_params_to_ui(params))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"读取参数失败: {exc}"))

    def _collect_changes(self) -> dict:
        changes = {}
        for name, var in self.param_vars.items():
            text = var.get().strip().replace("—", "")
            if not text:
                continue
            try:
                value = float(text)
            except ValueError:
                self._log(f"跳过非法数值: {name}={text}")
                continue
            previous = self.param_cache.get(name)
            if previous is None or abs(previous - value) > 1e-6:
                changes[name] = value
        return changes

    def _on_write_params(self) -> None:
        if not self._require_link():
            return
        changes = self._collect_changes()
        if not changes:
            self._log("没有检测到改动")
            return
        threading.Thread(target=self._write_params_worker, args=(changes,), daemon=True).start()

    def _write_params_worker(self, changes: dict) -> None:
        try:
            for name, value in changes.items():
                # telemhz 用 telem 命令下发而不是 set：固件在 telem 命令里会同时打开
                # 该链路的遥测订阅（串口默认不订阅），直接 set 只会改频率看不到数据。
                if name == "telemhz":
                    actual = float(self.link.set_telemetry(value))
                else:
                    actual = self.link.set_param(name, value)
                self.param_cache[name] = actual
                self.root.after(0, lambda n=name, v=actual: self._log(f"写入 {n} = {v:g}"))
            self.root.after(0, lambda: self._log("参数写入完成"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"写入参数失败: {exc}"))

    def _on_mode_changed(self) -> None:
        if self._suppress_mode_event or not self.link.connected:
            return
        mode = self.mode_var.get()
        threading.Thread(target=self._mode_worker, args=(mode,), daemon=True).start()

    def _on_rudinv_toggle(self) -> None:
        """舵机反转勾选框：连接状态下立即写入设备（参数 rudinv 0/1）。"""
        if self._rudinv_suppress:
            return
        if not self.link.connected:
            self._log("请先连接设备，再切换舵机方向")
            self._rudinv_suppress = True
            self.rudinv_var.set(bool(int(self.param_cache.get("rudinv", 0))))
            self._rudinv_suppress = False
            return
        value = 1.0 if self.rudinv_var.get() else 0.0
        threading.Thread(target=self._rudinv_worker, args=(value,), daemon=True).start()

    def _rudinv_worker(self, value: float) -> None:
        try:
            actual = self.link.set_param("rudinv", value)
            self.param_cache["rudinv"] = actual
            state_text = "反转" if int(actual) != 0 else "正常"
            self.root.after(0, lambda: self._log(f"舵机方向已设为: {state_text}（参数 rudinv={int(actual)}）"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"设置舵机反转失败: {exc}"))
            self.root.after(0, self._sync_rudinv_from_cache)

    def _sync_rudinv_from_cache(self) -> None:
        self._rudinv_suppress = True
        self.rudinv_var.set(bool(int(self.param_cache.get("rudinv", 0))))
        self._rudinv_suppress = False

    def _mode_worker(self, mode: str) -> None:
        try:
            self.link.set_mode(mode)
            self.param_cache["mode"] = 0.0 if mode == "single" else 1.0
            self.root.after(0, lambda: self._log(f"控制模式切换为 {mode}"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"切换模式失败: {exc}"))

    def _on_restore_defaults(self) -> None:
        if not self._require_link():
            return
        if not messagebox.askyesno("确认", "恢复设备出厂参数？\n（固件会同时写回板载 Flash，掉电后仍是出厂参数）"):
            return
        threading.Thread(target=self._restore_worker, daemon=True).start()

    def _restore_worker(self) -> None:
        try:
            self.link.defaults()
            params = self.link.dump_params()
            self._flash_info = self.link.flash_info()
            self.root.after(0, lambda: self._apply_params_to_ui(params))
            self.root.after(0, self._refresh_device_label)
            self.root.after(0, lambda: self._log("已恢复出厂参数并写入板载 Flash"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"恢复默认失败: {exc}"))

    # ------------------------------------------------- 板载 Flash / 参数表文件
    def _on_save_flash(self) -> None:
        if not self._require_link():
            return
        threading.Thread(target=self._save_flash_worker, daemon=True).start()

    def _save_flash_worker(self) -> None:
        try:
            self.link.save_flash()
            self._flash_info = self.link.flash_info()
            self.root.after(0, self._refresh_device_label)
            self.root.after(0, lambda: self._log("OK 参数已保存到板载 Flash（掉电不丢）"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"保存到 Flash 失败: {exc}"))

    def _on_load_flash(self) -> None:
        if not self._require_link():
            return
        if not messagebox.askyesno("确认", "从板载 Flash 重新载入参数？\n当前未保存的改动会丢失。"):
            return
        threading.Thread(target=self._load_flash_worker, daemon=True).start()

    def _load_flash_worker(self) -> None:
        try:
            self.link.load_flash()
            params = self.link.dump_params()
            self._flash_info = self.link.flash_info()
            self.root.after(0, lambda: self._apply_params_to_ui(params))
            self.root.after(0, self._refresh_device_label)
            self.root.after(0, lambda: self._log("已从板载 Flash 重新载入参数"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"从 Flash 载入失败: {exc}"))

    def _on_export_params(self) -> None:
        if not self._require_link():
            return
        path = filedialog.asksaveasfilename(
            title="保存参数表",
            defaultextension=".json",
            initialfile="boat_params.json",
            filetypes=[("参数表 JSON", "*.json"), ("所有文件", "*.*")],
        )
        if not path:
            return
        threading.Thread(target=self._export_worker, args=(path,), daemon=True).start()

    def _export_worker(self, path: str) -> None:
        try:
            params = self.link.save_params_to_file(path)
            self.root.after(0, lambda: self._log(f"参数表已保存: {path}（{len(params)} 项）"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"保存参数表失败: {exc}"))

    def _on_import_params(self) -> None:
        if not self._require_link():
            return
        path = filedialog.askopenfilename(
            title="选择参数表文件",
            filetypes=[("参数表 JSON", "*.json"), ("所有文件", "*.*")],
        )
        if not path:
            return
        if not messagebox.askyesno("确认",
                                   f"把参数表写入设备？\n{path}\n\n写入后可点『保存到板载Flash』固化。"):
            return
        threading.Thread(target=self._import_worker, args=(path,), daemon=True).start()

    def _import_worker(self, path: str) -> None:
        try:
            applied, skipped = self.link.apply_params_from_file(path)
            params = self.link.dump_params()
            self.root.after(0, lambda: self._apply_params_to_ui(params))
            detail = f"，忽略未知参数 {len(skipped)} 项" if skipped else ""
            self.root.after(0, lambda: self._log(f"参数表写入完成: 成功 {len(applied)} 项{detail}"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"写入参数表失败: {exc}"))

    # ============================================================== 遥测控制
    def _on_apply_telem_hz(self) -> None:
        """把「遥测频率」输入框的值下发给设备（1~50Hz）。"""
        if not self._require_link():
            return
        text = self.telem_hz_var.get().strip()
        try:
            hz = int(round(float(text)))
        except ValueError:
            messagebox.showwarning("提示", f"遥测频率不是合法数字: {text!r}")
            return
        hz = max(1, min(50, hz))
        self.telem_hz_var.set(str(hz))
        threading.Thread(target=self._telem_hz_worker, args=(hz,), daemon=True).start()

    def _telem_hz_worker(self, hz: int) -> None:
        try:
            actual = self.link.set_telemetry(hz)
            self.root.after(0, lambda: self._log(f"遥测推送频率已设为 {actual}Hz"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"设置遥测频率失败: {exc}"))

    def _on_udpb_toggle(self) -> None:
        """UDP 广播遥测开关（勾选=开）。"""
        if not self.link.connected:
            self.udpb_var.set(False)
            self._log("请先连接设备，再切换 UDP 广播")
            return
        enable = bool(self.udpb_var.get())
        threading.Thread(target=self._udpb_worker, args=(enable,), daemon=True).start()

    def _udpb_worker(self, enable: bool) -> None:
        try:
            self.link.set_udp_broadcast(enable)
            self.root.after(0, lambda: self._log(f"UDP 广播遥测已{'开启' if enable else '关闭'}"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"切换 UDP 广播失败: {exc}"))
            self.root.after(0, lambda: self.udpb_var.set(not enable))

    def _on_wifi_dialog(self) -> None:
        """WiFi 配置小对话框：SSID / 密码 / 应用。"""
        if not self.link.connected:
            messagebox.showwarning("提示", "请先连接设备（串口/TCP/BLE）")
            return

        dialog = tk.Toplevel(self.root)
        dialog.title("WiFi 配置")
        dialog.transient(self.root)
        dialog.resizable(False, False)

        current = self.link.net or {}
        ttk.Label(dialog, text=f"当前模式: {current.get('mode', '—')}    "
                              f"IP: {current.get('ip', '—')}    "
                              f"SSID: {current.get('ssid', '—')}").grid(
            row=0, column=0, columnspan=2, sticky="w", padx=10, pady=(10, 6))

        ttk.Label(dialog, text="SSID").grid(row=1, column=0, sticky="e", padx=(10, 6), pady=4)
        ssid_var = tk.StringVar(value=str(current.get("ssid", "")))
        ttk.Entry(dialog, textvariable=ssid_var, width=28).grid(row=1, column=1, sticky="w", padx=(0, 10), pady=4)

        ttk.Label(dialog, text="密码").grid(row=2, column=0, sticky="e", padx=(10, 6), pady=4)
        pass_var = tk.StringVar()
        ttk.Entry(dialog, textvariable=pass_var, width=28, show="*").grid(
            row=2, column=1, sticky="w", padx=(0, 10), pady=4)
        ttk.Label(dialog, text="（SSID/密码不能含空格；应用后设备会重连，"
                              "若当前走 TCP 可能短暂断开）",
                  foreground="#777").grid(row=3, column=0, columnspan=2, sticky="w", padx=10)

        buttons = ttk.Frame(dialog)
        buttons.grid(row=4, column=0, columnspan=2, sticky="e", padx=10, pady=(8, 10))

        def apply_wifi() -> None:
            ssid = ssid_var.get().strip()
            password = pass_var.get().strip()
            if not ssid:
                messagebox.showwarning("提示", "SSID 不能为空", parent=dialog)
                return
            if " " in ssid or " " in password:
                messagebox.showwarning("提示", "SSID / 密码不能包含空格", parent=dialog)
                return
            start_button.configure(state=tk.DISABLED)
            threading.Thread(target=self._wifi_worker, args=(dialog, ssid, password), daemon=True).start()

        start_button = ttk.Button(buttons, text="应用", width=10, command=apply_wifi)
        start_button.pack(side=tk.LEFT, padx=4)
        ttk.Button(buttons, text="关闭", width=10, command=dialog.destroy).pack(side=tk.LEFT, padx=4)
        dialog.grab_set()

    def _wifi_worker(self, dialog: tk.Toplevel, ssid: str, password: str) -> None:
        try:
            self.link.set_wifi(ssid, password)
            info = {}
            try:
                info = self.link.net_info()
            except Exception:  # noqa: BLE001 - 重连过程中 net 可能超时，不影响保存结果
                info = {}
            text = f"WiFi 已保存: SSID={ssid}"
            if info:
                text += f"  模式={info.get('mode')}  IP={info.get('ip')}  RSSI={info.get('rssi')}dBm"
            self.root.after(0, lambda: self._log(text))
            self.root.after(0, dialog.destroy)
        except Exception as exc:  # noqa: BLE001
            message = str(exc)

            def report() -> None:
                self._log(f"WiFi 配置失败: {message}")
                try:
                    dialog.destroy()
                except Exception:
                    pass
            self.root.after(0, report)

    # ============================================================== IMU 管理
    #
    # 线程约定（与 _read_params_worker 等完全一致）：
    #   按钮回调只在主线程里读控件 / 起线程；
    #   后台线程只做"发命令 + 等应答"，碰界面的部分统统 root.after(0, ...)。
    # 这样慢链路（BLE 一次命令几百 ms）也不会把 tkinter 主循环卡住。
    def _set_imu_widgets(self, enabled: bool) -> None:
        """按链路状态启用/禁用 IMU 操作控件（UDP 只读链路也按禁用处理）。"""
        state = tk.NORMAL if enabled else tk.DISABLED
        for button in (self.btn_imu_scan, self.btn_imu_auto, self.btn_imu_del, self.btn_imu_add):
            button.configure(state=state)
        combo_state = "readonly" if enabled else tk.DISABLED
        for combo in (self.imu_bus_box, self.imu_type_box, self.imu_fuse_box):
            combo.configure(state=combo_state)
        self.imu_pin_entry.configure(state=state)
        if not enabled:
            self.imu_status_var.set("未连接：先连接设备再管理 IMU")

    def _refresh_imu_list(self) -> None:
        """把 link.imu 里的槽位重画到列表（主线程调用）。"""
        sensors = list(self.link.imu.get("sensors", []) or [])
        self.imu_list.delete(0, tk.END)
        for position, sensor in enumerate(sensors):
            try:
                index = int(sensor.get("index", position))
            except (TypeError, ValueError):
                index = position
            self.imu_list.insert(tk.END, imu_sensor_text(index, sensor))
            if not int(sensor.get("ok", 0) or 0):
                # 读不到的槽位标红：排障时一眼能看出是哪一路掉了
                self.imu_list.itemconfig(tk.END, foreground="#a33")
        self._update_imu_status()

    def _update_imu_status(self) -> None:
        """融合状态那一行："当前生效：卡尔曼（2 个传感器）"。

        为什么优先用 `device_state`（$TLM）而不是 `link.imu`：`fuse` 改完要等
        固件下一个控制周期才真正切换 kf，$TLM 每周期刷新最新事实；而 `$IMU`
        只在命令应答时发，拿它当实时状态会滞后。没有 $TLM 时才退回 $IMU。
        """
        if not self.link.connected:
            self.imu_status_var.set("未连接：先连接设备再管理 IMU")
            return
        state = self.device_state
        # $TLM 里有 imus/kf（或活跃数 >0）才算"设备上报了 IMU 信息"；老固件的
        # $TLM 没有这两个 key，此时 imu_count 会一直是默认 0，不能拿它当事实，
        # 否则会显示成"0 个传感器"误导用户。
        tlm_has_imu = bool(
            state is not None and state.has_tlm
            and (state.imu_count > 0 or state.kf_active)
        )
        if not self._imu_loaded and not tlm_has_imu:
            self.imu_status_var.set("当前生效：—（设备未上报 IMU 信息）")
            return
        if tlm_has_imu:
            count = int(state.imu_count)
            kf = bool(state.kf_active)
        else:
            count = int(self.link.imu.get("n", 0) or 0)
            kf = bool(int(self.link.imu.get("kf", 0) or 0))
        self.imu_status_var.set(f"当前生效：{'卡尔曼' if kf else '互补滤波'}（{count} 个传感器）")

    def _apply_imu_state(self, message: str = "") -> None:
        """一条 imu 命令成功后（主线程）：刷新列表 + 状态行 + 日志。"""
        self._imu_loaded = True
        self._refresh_imu_list()
        if message:
            self._log(message)

    def _sync_imu_fuse_from_cache(self) -> None:
        """把 param_cache 里的 fuse 回填到下拉框（程序化设置，不触发下发）。"""
        try:
            value = int(float(self.param_cache.get("fuse", 1)))
        except (TypeError, ValueError):
            value = 1
        label = FUSE_LABEL_BY_VALUE.get(value, FUSE_LABEL_BY_VALUE[1])
        self._imu_fuse_suppress = True
        self.imu_fuse_var.set(label)
        self._imu_fuse_suppress = False

    def _selected_imu_index(self):
        """返回列表里选中行的槽位号；没选中返回 None。

        行号通常就等于 s<i> 的 i（协议保证连续不跳号），但这里仍然从当前
        快照的 index 字段取一次：万一列表还没跟上帧（刚 add/del 完），
        按快照删才不会删错。
        """
        selection = self.imu_list.curselection()
        if not selection:
            return None
        position = int(selection[0])
        sensors = list(self.link.imu.get("sensors", []) or [])
        if 0 <= position < len(sensors):
            try:
                return int(sensors[position].get("index", position))
            except (TypeError, ValueError):
                return position
        return position

    def _on_imu_scan(self) -> None:
        if not self._require_link():
            return
        threading.Thread(target=self._imu_scan_worker, daemon=True).start()

    def _imu_scan_worker(self) -> None:
        try:
            self.link.imu_scan()
            self.root.after(0, lambda: self._apply_imu_state("IMU 重新扫描完成"))
        except Exception as exc:  # noqa: BLE001
            # 用默认参数把异常文本绑进 lambda：except 块结束后 exc 会被删除
            self.root.after(0, lambda e=exc: self._log(f"IMU 重新扫描失败: {e}"))

    def _on_imu_auto(self) -> None:
        if not self._require_link():
            return
        # auto 会清掉手工配置（真机写 NVS），先问一句；代价是用户点一下要等弹窗。
        if not messagebox.askyesno(
            "确认", "回到自动检测？\n手工添加的 IMU 配置会被清除（设备立即写 NVS）。"):
            return
        threading.Thread(target=self._imu_auto_worker, daemon=True).start()

    def _imu_auto_worker(self) -> None:
        try:
            self.link.imu_auto()
            self.root.after(0, lambda: self._apply_imu_state("已恢复自动检测（imu auto）"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda e=exc: self._log(f"IMU 自动检测失败: {e}"))

    def _on_imu_del(self) -> None:
        if not self._require_link():
            return
        index = self._selected_imu_index()
        if index is None:
            self._log("请先在 IMU 列表里选中一个传感器，再点『删除选中』")
            return
        threading.Thread(target=self._imu_del_worker, args=(index,), daemon=True).start()

    def _imu_del_worker(self, index: int) -> None:
        try:
            self.link.imu_del(index)
            self.root.after(0, lambda: self._apply_imu_state(f"已删除传感器 {index}（imu del）"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda e=exc: self._log(f"删除 IMU 失败: {e}"))

    def _on_imu_add(self) -> None:
        if not self._require_link():
            return
        bus = self.imu_bus_var.get().strip().lower()
        pin = self.imu_pin_var.get().strip()
        imu_type = self.imu_type_var.get().strip().lower()
        # 先在主线程校验：地址/CS 写错时直接提示，不用起线程也不用等设备 ERR
        try:
            pin_text = normalize_imu_pin(bus, pin)
        except ValueError as exc:
            self._log(f"添加 IMU 失败: {exc}")
            return
        if imu_type not in IMU_TYPES:
            self._log(f"添加 IMU 失败: 不支持的型号 {imu_type!r}")
            return
        threading.Thread(target=self._imu_add_worker, args=(bus, pin_text, imu_type),
                         daemon=True).start()

    def _imu_add_worker(self, bus: str, pin: str, imu_type: str) -> None:
        try:
            self.link.imu_add(bus, pin, imu_type)
            self.root.after(
                0, lambda: self._apply_imu_state(f"已添加传感器 {imu_type} {bus}:{pin}（imu add）"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda e=exc: self._log(f"添加 IMU 失败: {e}"))

    def _on_imu_fuse_changed(self) -> None:
        """融合方式下拉：写参数 fuse（0/1/2），立刻下发到设备。"""
        if self._imu_fuse_suppress:
            return
        value = FUSE_VALUE_BY_LABEL.get(self.imu_fuse_var.get())
        if value is None:
            return
        if not self._require_link():
            self._sync_imu_fuse_from_cache()
            return
        threading.Thread(target=self._imu_fuse_worker, args=(value,), daemon=True).start()

    def _imu_fuse_worker(self, value: int) -> None:
        try:
            actual = self.link.set_param("fuse", value)
            self.param_cache["fuse"] = actual
            name = FUSE_MODE_SHORT.get(int(actual), str(actual))
            self.root.after(0, lambda: self._log(f"融合方式已设为 {name}（fuse={int(actual)}）"))
            self.root.after(0, self._sync_imu_fuse_from_cache)
            # $TLM 下一周期会带新的 fuse/kf，状态行由 _update_imu_status 自动跟上
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda e=exc: self._log(f"设置融合方式失败: {e}"))
            self.root.after(0, self._sync_imu_fuse_from_cache)

    # ============================================================== 遥测记录
    def _on_toggle_record(self) -> None:
        """「记录遥测」：第一次点选文件开始记录，再点一次停止。"""
        if self.recorder.active:
            path = self.recorder.path
            rows = self.recorder.rows
            self.recorder.stop()
            if self.btn_record is not None:
                self.btn_record.configure(text="记录遥测")
            self._log(f"遥测记录已停止: {path}（共 {rows} 行）")
            return

        path = filedialog.asksaveasfilename(
            title="保存遥测 CSV",
            defaultextension=".csv",
            initialfile=time.strftime("telemetry_%Y%m%d_%H%M%S.csv"),
            filetypes=[("CSV 文件", "*.csv"), ("所有文件", "*.*")],
        )
        if not path:
            return
        try:
            self.recorder.start(path)
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("记录失败", str(exc))
            return
        if self.btn_record is not None:
            self.btn_record.configure(text="停止记录")
        self._log(f"开始记录遥测 → {path}（每帧 $HB/$TLM 追加一行，再点一次停止）")

    # ================================================================== 工具
    def _on_calibrate(self) -> None:
        if not self._require_link():
            return
        if not messagebox.askyesno("确认", "陀螺零偏校准需要船体静止且未解锁，继续？"):
            return
        threading.Thread(target=self._simple_worker, args=(self.link.calibrate, "陀螺校准完成"),
                         daemon=True).start()

    def _on_zero_yaw(self) -> None:
        if not self._require_link():
            return
        threading.Thread(target=self._simple_worker, args=(self.link.zero_yaw, "航向角已清零"),
                         daemon=True).start()

    def _on_reset(self) -> None:
        if not self._require_link():
            return
        if not messagebox.askyesno("确认", "软复位 MCU？链路会短暂断开，需要重新连接。"):
            return
        threading.Thread(target=self._simple_worker, args=(self.link.reset, "已发送软复位"),
                         daemon=True).start()

    def _on_stop(self) -> None:
        if not self.link.connected:
            return
        threading.Thread(target=self._simple_worker, args=(self.link.stop, "已发送 stop（输出安全态）"),
                         daemon=True).start()
        self.bench_var.set(False)
        self._bench_on = False
        self._set_bench_widgets(False)

    def _simple_worker(self, func, message: str) -> None:
        try:
            func()
            self.root.after(0, lambda: self._log(message))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"操作失败: {exc}"))

    # ================================================================== 台架
    def _on_bench_toggle(self) -> None:
        if not self.link.connected:
            self.bench_var.set(False)
            return
        enable = bool(self.bench_var.get())
        if enable and not messagebox.askyesno("确认", "进入台架模式会直接驱动电调/舵机，请确认已拆桨！继续？"):
            self.bench_var.set(False)
            return
        threading.Thread(target=self._bench_worker, args=(enable,), daemon=True).start()

    def _bench_worker(self, enable: bool) -> None:
        try:
            self.link.bench(enable)
            self._bench_on = enable
            self.root.after(0, lambda: self._set_bench_widgets(enable))
            self.root.after(0, lambda: self._log("台架模式已开启" if enable else "台架模式已关闭"))
        except Exception as exc:  # noqa: BLE001
            self.root.after(0, lambda: self._log(f"台架模式切换失败: {exc}"))

    def _set_bench_widgets(self, enabled: bool) -> None:
        state = tk.NORMAL if enabled else tk.DISABLED
        self.thr_scale.configure(state=state)
        self.rud_scale.configure(state=state)
        if not enabled:
            self.thr_var.set(1000)
            self.rud_var.set(1500)
        self.thr_label.configure(text=str(self.thr_var.get()))
        self.rud_label.configure(text=str(self.rud_var.get()))

    def _on_bench_slider(self, _value=None) -> None:
        throttle = int(float(self.thr_var.get()))
        rudder = int(float(self.rud_var.get()))
        self.thr_label.configure(text=str(throttle))
        self.rud_label.configure(text=str(rudder))
        if not self._bench_on or not self.link.connected:
            return
        now = time.monotonic()
        if now - self._bench_last_send < 0.05:  # 20Hz 限速，避免刷爆串口
            return
        self._bench_last_send = now
        self.link.drive(throttle_us=throttle, rudder_us=rudder)

    # ================================================================== 杂项
    def _require_link(self) -> bool:
        if not self.link.connected:
            messagebox.showwarning("提示", "请先连接设备")
            return False
        if self.link.readonly:
            messagebox.showwarning("提示", "UDP 为只读链路，只能接收遥测，不能下发命令")
            return False
        return True

    def _log(self, message: str) -> None:
        timestamp = time.strftime("%H:%M:%S")
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, f"[{timestamp}] {message}\n")
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _on_close(self) -> None:
        self._closing = True
        # 记录器必须显式停掉，否则文件句柄一直开着（Windows 上会锁文件）
        try:
            if self.recorder.active:
                self.recorder.stop()
        except Exception:  # noqa: BLE001
            pass
        try:
            self.link.disconnect()
        except Exception:  # noqa: BLE001
            pass
        self.root.destroy()


def main(argv: list[str]) -> int:
    use_mock = "--mock" in argv
    root = tk.Tk()

    if use_mock:
        link = BoatLink()
        app = TuneApp(root, link=link)
        root.after(100, lambda: _connect_mock(app, link))
    else:
        TuneApp(root)

    root.mainloop()
    return 0


def _connect_mock(app: TuneApp, link: BoatLink) -> None:
    """--mock 演示模式：用模拟设备自动连接。"""
    from mock_device import MockSerial

    link.connect(transport=MockSerial())
    app._set_connected_ui(True)
    app._log("已连接模拟设备（--mock），可完整试用调参与遥测功能")


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
