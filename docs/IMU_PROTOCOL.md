# 多 IMU / SPI 兼容 / 卡尔曼融合 —— 协议与接口变更说明（固件 ↔ 地面站 对接基线）

> 本文件是**给地面站（host/）开发用的契约**，固件侧严格按此实现。
> 所有帧仍为 ASCII、`\r\n` 结尾、不区分大小写；旧帧（`$HB/$TLM/$NET/$P/$F/$READY/$BYE`）
> 的已有字段**一个都不改**，只做"新增"。

## 1. 支持哪些传感器、怎么接

| 型号 | 总线 | 地址 / CS | WHO_AM_I |
| --- | --- | --- | --- |
| MPU6050 | I2C | 0x68（AD0=0）或 0x69 | 寄存器 0x75 → 0x68 |
| MPU6500 | I2C 或 **SPI** | 0x68/0x69（AD0）／CS 脚 | 寄存器 0x75 → 0x70 |
| MPU9250（兼容 MPU6500） | I2C 或 SPI | 同上 | 0x75 → 0x71 |
| LSM6DS3 | I2C 或 SPI | 0x6A/0x6B ／CS 脚 | 寄存器 0x0F → 0x69 |
| LSM6DS3TR-C（含 LSM6DSL） | I2C 或 SPI | 0x6A/0x6B ／CS 脚 | 0x0F → 0x6A |

- 默认 **I2C 总线**：SDA=GPIO21 / SCL=GPIO22（400 kHz）。
- 默认 **SPI 总线**：SCK=GPIO18 / MISO=GPIO19 / MOSI=GPIO23，CS 默认 **GPIO4 与 GPIO13**
  （最多 2 片 SPI 传感器；如改接线见 `include/app_config.h`）。
- 最多 **4 个传感器**同时工作（I2C + SPI 混合都可以）。全部按"同向安装"处理。

## 2. 自动检测与手工配置

上电流程：

1. NVS 里**没有**手工配置 → **自动探测**：I2C 扫 0x68/0x69/0x6A/0x6B；SPI 逐个 CS 探测
   （分别按 InvenSense / ST 两种协议读 ID）。识别到型号就加入传感器列表并配置。
2. NVS 里**有**手工配置（用 `imu add` 存过）→ 只用手工列表，逐个校验（读 ID 对不上则标记失败）。
3. `imu scan`：重新探测（自动模式）或重新校验（手工模式）。
4. `imu auto`：清除手工配置，回到自动探测。

> 设计意图：**能自动检测就自动**；如果模块 CS 脚不是默认的 4/13，或者 I2C 地址被 AD0 改到
> 不常见值，自动探测会漏掉，此时用 `imu add` 在**地面站里手工指定**（掉电保存在 NVS）。

## 3. 新增帧 `$IMU`

`imu` 命令的应答（也用于 `imu scan` / `imu add` / `imu del` / `imu auto` 之后的状态回读）：

```
$IMU,n=<活跃数>,nf=<失败数>,fuse=<0|1|2>,kf=<0|1>,sz=<槽位数>,s0=<type>:<bus>:<pin>:<ok>,s1=...
```

| 字段 | 含义 |
| --- | --- |
| `n` | 当前读取正常的传感器数（≥1 才能解锁，0 会进 FAULT） |
| `nf` | 探测到/配置了但读取失败的数量 |
| `fuse` | 融合模式参数（0=只用互补滤波，1=自动：≥2 个传感器才用卡尔曼，2=强制卡尔曼） |
| `kf` | 本周期实际是否在用卡尔曼（1/0），由 `fuse` 与活跃数决定 |
| `sz` | 传感器槽位总数（含失败的） |
| `s<i>` | 第 i 个槽位：`type:bus:pin:ok`，i 从 0 起，连续不跳号 |

- `type` ∈ `mpu6050` / `mpu6500` / `mpu9250` / `lsm6ds3` / `lsm6ds3trc` / `unknown`
- `bus` ∈ `i2c` / `spi`
- `pin`：I2C 时是**十六进制地址字符串**（`68`/`69`/`6a`/`6b`），SPI 时是**十进制 CS 编号**（`4`/`13`）
- `ok` ∈ `0|1`

示例（两个传感器，一个正常一个掉线）：

```
$IMU,n=1,nf=1,fuse=1,kf=0,sz=2,s0=mpu6500:spi:4:1,s1=lsm6ds3trc:i2c:6a:0
```

## 4. 新增帧 `$IMU` 的诊断细节（可选扩展，防空）

`imu info <i>` 可以返回一行人读文本（`OK imu[0] ...`），地面站不强制解析。

## 5. `$TLM` 追加字段

在 `$TLM` **末尾**（`fw=` 之后）追加三个 key：

```
...,loop=<us>,fw=<ver>,imus=<活跃传感器数>,fuse=<0|1|2>,kf=<0|1>
```

旧解析按 key 取值，不认识就忽略；新地面站据此显示"IMU 数 / 融合方式"。

## 6. 新增命令

| 命令 | 作用 | 应答 |
| --- | --- | --- |
| `imu` | 查看传感器列表与融合状态 | `$IMU,` 帧 + `OK imu` |
| `imu scan` | 重新探测/校验 | `$IMU,` 帧 + `OK imu scan` |
| `imu auto` | 清除手工配置，回到自动探测 | `$IMU,` 帧 + `OK imu auto` |
| `imu add i2c <addr> <type>` | 手工添加 I2C 传感器，addr 写法见下方规则 | `$IMU,` + `OK imu add` |
| `imu add spi <cs> <type>` | 手工添加 SPI 传感器，cs 为 GPIO 号（十进制） | `$IMU,` + `OK imu add` |
| `imu del <index>` | 删除手工配置中第 index 项（0 起） | `$IMU,` + `OK imu del` |
| `imu info <index>` | 打印某传感器的详细状态（人读，**OK 行在最后**，前面 3 行是 gyro/accel/bias） | `OK imu[i] ...` |

**I2C 地址书写规则**（避免 `68` 被当成十进制）：

| 写法 | 解释为 |
| --- | --- |
| `0x6a` / `0X6A` | 十六进制 0x6A |
| `6a`、`68`、`69`（1~2 位） | **十六进制**（I2C 地址惯例） |
| `106`（3 位以上） | 十进制 106 = 0x6A |
| `spi` 的 cs | 一律十进制 GPIO 号；不允许 0~3、6~11、34~39 |

- `type` 取值同上（`mpu6050|mpu6500|mpu9250|lsm6ds3|lsm6ds3trc`）。
- `imu add` / `imu del` 会**立即写 NVS**（掉电保存），并立即重新探测/校验。
- 失败应答：`ERR imu: ...`（例如 `ERR imu: index out of range`、`ERR imu: unknown type`）。

## 7. 新增参数（`dump` 里会多 4 行）

| 参数 | 范围 | 默认 | 含义 |
| --- | --- | --- | --- |
| `fuse` | 0~2 | 1 | 融合模式：0=互补(单传感器)，1=自动(≥2 用卡尔曼)，2=强制卡尔曼 |
| `kfqa` | 0~100 | 3.0 | 卡尔曼过程噪声 Q_angle，单位 deg²/s |
| `kfqb` | 0~100 | 10.0 | 卡尔曼陀螺零偏过程噪声 Q_bias，单位 deg²/s³ |
| `kfr` | 0.1~1000 | 80.0 | 卡尔曼测量噪声 R，单位 deg²（多传感器时按 1/n 自动减小） |

`参数表总数 33 → 37`，`$READY` 的第三字段（参数个数）会变成 37，地面站不要硬编码。

## 8. 地面站需要做的事（判定标准）

1. `boatlink.py`：解析 `$IMU`（字段见上），存 `self.imu = {n, nf, fuse, kf, sz, sensors:[{type,bus,pin,ok}]}`；
   `DeviceState` 增加 `imu_count`、`fuse_mode`、`kf_active`（从 `$TLM` 的 `imus/fuse/kf` 读）；
   新增方法 `imu_info()`、`imu_scan()`、`imu_auto()`、`imu_add(bus, pin, type)`、`imu_del(index)`。
2. `gui.py`：新增「IMU」分组：
   - 传感器列表框（每行 `0  mpu6500  spi:4  正常`，失败标红/标"失败"）；
   - 三个按钮：`重新扫描`、`自动检测`、`删除选中`；
   - 添加行：总线下拉（i2c/spi）+ 地址/CS 输入框 + 型号下拉 + `添加` 按钮；
   - 融合方式下拉：`0 互补滤波 / 1 自动 / 2 强制卡尔曼`，旁边显示"当前生效：卡尔曼(2 个传感器)"；
   - 遥测面板里加两项：`IMU 数量`、`融合方式`。
3. `cli.py`：`/imu`、`/imu scan`、`/imu auto`、`/imu add i2c 6a lsm6ds3trc`、`/imu del 0` 透传；
   `--monitor` 行里附带 `imus=` 与 `kf=`。
4. `mock_device.py`：默认模拟 1 个 `mpu6050:i2c:68:1`；实现上述 6 个命令、`$IMU` 帧、
   `$TLM` 三个新 key、4 个新参数；加一个 `--imu-multi` 开关模拟 2 个传感器（便于测融合显示）。
5. `selftest.py`：新增覆盖 —— `$IMU` 解析（含 0/1/2/3 个传感器）、`imu add/del/auto/scan`
   应答与状态刷新、`$TLM` 新 key、GUI 的 IMU 分组能建起来并刷新、mock 多传感器模式。
   保持原有 94 项继续通过（总数应 ≥110）。

## 9. 固件侧行为细节（地面站可依赖）

- `n=0`（所有传感器都读不到）时设备进入 `FAULT`，不能解锁；`cal` 会重新逐传感器校准零偏。
- `imu add` 之后如果探测失败，该槽位仍会出现在 `$IMU` 里并标 `ok=0`（方便排障）。
- 串口默认仍不主动推遥测；`$IMU` 只在命令应答时发（不周期广播）。
- `$TLM` 的 `imus/fuse/kf` 每个遥测周期都会刷新。
