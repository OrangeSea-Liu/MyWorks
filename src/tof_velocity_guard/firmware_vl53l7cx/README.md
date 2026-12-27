# STM32F103CBT6 四向 VL53L7CX 安全冗余采集板固件（GCC 工程）

本目录为 **STM32F103CBT6（128 KB Flash / 20 KB RAM）+ 四向 VL53L7CX（60°×60° 多区 ToF）** 采集板的完整 GCC 固件工程，兼容原 `SCH_Schematic1_2026-12-04.pdf` 电路板（原位替换 `U11`：`STM32F103C8T6 → STM32F103CBT6`，并将四路模块更换为 VL53L7CX），与上位机 ROS1 节点 `tof_velocity_guard`（`protocol:=tof2`）和 `px4ctrl` 无缝配套。

> 旧版 `STM32F103C8T6 + VL53L0X` 固件完整保留在兄弟目录 `../firmware/` 中，互不干扰。

## 1. 实测资源占用（STM32F103CBT6）

- **默认模式（`4×4 @ 30 Hz`，460800 bps，33 ms 低延迟安全冗余）**：
  - Flash：`98,760 B`（`96.4 KB / 128 KB`，剩余 `31.6 KB`）
  - RAM：`13,024 B`（`12.7 KB / 20 KB`，剩余 `7.3 KB` 给栈）
- **可选高分辨率模式（`8×8 @ 15 Hz`）**：编译时加 `RES=8 FREQ=15` 即可切换，无需改代码。

## 2. 硬件引脚对照（沿用原板 `SCH_Schematic1_2026-12-04.pdf`）

- 主控：`STM32F103CBT6`（LQFP-48 引脚与原 `C8T6` 100% 一致），外部 `8 MHz` 晶振（倍频至 `72 MHz`）
- 共享硬件 I2C1：`PB6`（SCL）、`PB7`（SDA），`400 kHz`，16 位寄存器地址传输
- 串口输出：`PA9`（USART1_TX）→ 板载 `CH340N` → USB Type-C（默认 **`460800 8N1`**，1 KB 中断环形队列）
- 模块排针对应：`VIN / GND / SCL / SDA / INT / LPn` ↔ 原板 `VIN / GND / SCL / SDA / GPIO1 / XSHUT`

| 方向 | LPn 引脚（开漏） | INT 引脚 | 分配 7 位 / 8 位 I2C 地址 |
| :---: | :---: | :---: | :---: |
| 前（Front） | `PB12` | `PA0` | `0x30` (`0x60`) |
| 后（Rear） | `PB13` | `PA1` | `0x31` (`0x62`) |
| 左（Left） | `PB14` | `PA2` | `0x32` (`0x64`) |
| 右（Right） | `PB15` | `PA3` | `0x33` (`0x66`) |

> **上电时间说明**：开机依次给 4 颗 VL53L7CX 灌入 84 KB 微码约需 **8 ~ 9 秒**，随后立即开始 30 Hz 连续输出 `TOF2` 二进制帧。

## 3. 二进制 `TOF2` 协议格式（STM32 初筛 + 保底 + 矩阵）

- 单帧长度：`4×4` 为 **152 字节**（`8×8` 为 **536 字节**），小端字节序，`CRC-16/CCITT-FALSE`（初值 `0xFFFF`，多项式 `0x1021`）：
  - `0..1`：帧头 `0xAA 0x55`
  - `2`：`ver = 0x02`
  - `3`：`res`（`4` 或 `8`）
  - `4`：`sensor_mask`（bit0~3 分别对应前/后/左/右在线健康标志；`0` = 掉线故障，上位机自动硬停机）
  - `5`：`flags`（`0x03` = 已做 `status+sigma` 初筛且携带保底距离）
  - `6..9`：`seq`（`uint32_t`）
  - `10..13`：`t_ms`（`uint32_t`）
  - `14..21`：`fallback_mm[4]`（STM32 中间两行抗飞点保底距离，上位机 IMU 断连时自动降级采用）
  - `22..(22+8*res*res-1)`：4 路初筛后每格距离（`uint16_t`：`0x0000` 无效/高噪点，`0xFFFF` 空旷无障，`1..3500` 有效毫米值）
  - 末尾 2 字节：`crc16`（`uint16_t`）

## 4. 一键编译与烧录（Orange Pi / Linux）

```bash
# 编译并同步 release/VL53L7CX_Quad.{bin,hex}（默认 4x4 @ 30 Hz）
make -C ~/MyWorks/src/tof_velocity_guard/firmware_vl53l7cx -j8 release

# （可选）切换 8x8 @ 15 Hz 模式编译：
make -C ~/MyWorks/src/tof_velocity_guard/firmware_vl53l7cx -j8 clean release RES=8 FREQ=15

# 一键编译 + 搬移 + ST-LINK SWD 烧录（推荐，H7 接口）
make -C ~/MyWorks/src/tof_velocity_guard/firmware_vl53l7cx -j8 flash

# 一键编译 + 搬移 + USB-C 串口 ISP 烧录（BOOT0 临时拉高 + 复位后执行）
make -C ~/MyWorks/src/tof_velocity_guard/firmware_vl53l7cx -j8 flash-uart
```

## 5. 上位机 ROS1 一键启动与验证

```bash
source /opt/ros/noetic/setup.bash && source ~/MyWorks/devel/setup.bash

# 1. 单独启动 VL53L7CX 解包与姿态安全滤波（自动使用 460800 波特率、3.5 m 量程、/mavros/imu/data）
roslaunch tof_velocity_guard serial_range.launch protocol:=tof2 port:=/dev/ttyUSB0

# 查看四向 Range、8 方向 LaserScan、以及调试 3D 点云（RViz 可订阅 /tof/cloud 和 /tof/sector_scan）
rostopic echo /tof/front
rostopic echo /tof/sector_scan

# 2. 联动 EGO-Planner + 速度护航
roslaunch tof_velocity_guard run_with_ego.launch protocol:=tof2

# 3. 联动 PX4CTRL 实飞
roslaunch px4ctrl run_with_fastlio.launch protocol:=tof2
```

> **首次装机核对朝向**：启动 `serial_range.launch protocol:=tof2` 后在 RViz 打开 `/tof/cloud`，用手分别挡住传感器上方和左侧；如果点云上下或左右颠倒，在 launch 参数加上 `flip_vertical:=true` 或 `flip_horizontal:=true` 即可，无需重烧单片机。
