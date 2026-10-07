# IMU1 串口协议与固件验收

ESP32-C3 原生 USB CDC（VID 303A / PID 1001），PC 以 921600 打开串口。USB CDC 的实际带宽不受这个波特率限制。固件没有启动 Wi-Fi / BLE。

连接：GPIO8 → SDA（用户所称 SDL），GPIO9 → SCL，GPIO10 ← MPU6050 INT；共地，I2C 逻辑电平 3.3 V。GPIO8 / GPIO9 是 C3 的启动配置脚，重启时不能被外部电路强拉低；本固件不会操作 GPIO18 / GPIO19 USB 数据脚。

## 固件配置

- 自动检测 I2C 地址 0x68 / 0x69，严格验证 WHO_AM_I = 0x68。
- I2C 400 kHz；DATA_RDY 上升沿 ISR 使用 `esp_timer_get_time()` 记录 64 位微秒时间。
- 当前源码默认 1000 Hz；`firmware/platformio.ini` 的 `IMU_SAMPLE_HZ=500` 可回退 500 Hz。修改源码不会改变已烧录设备的频率，实机值以状态帧 `sample_hz` 和接收率验收为准。
- gyro ±2000 °/s，16.4 LSB/(°/s)；accel ±4 g，8192 LSB/g。
- DLPF_CFG=2：gyro 98 Hz / 约 2.8 ms 群延迟，accel 94 Hz / 约 3 ms。DRDY 时间不是物理运动时刻；主机的端到端时间标定应包含该延迟。
- 不启动 FIFO / DMP；主机不接收时丢弃过期样本，不积累长队列。I2C 错误、采集覆盖、USB 写入丢弃有计数。缺少 INT 时退回带 `POLLED` 标志的轮询，不能把轮询数据当作精确的中断时间。
- USB 软件 TX byte ring 缩至 80 字节（2 个完整帧，硬件 USB FIFO 独立），样本 / SYNC / 状态共用。容量不足就丢弃本次发送，连续堵塞 10 ms 后清理软件队列并恢复端点检测；PC 根据序号缺失统计实际未收到的样本。固件保留整包容量检查，避免固定框架版本 HWCDC 在零超时、部分写入时的重试计数下溢。这里的 `Serial.flush()` 恢复行为依赖固定版本 `espressif32@6.10.0` / Arduino ESP32 2.0.17，升级框架必须复核。
- 采集在独立 FreeRTOS 优先级 4 任务运行，由 GPIO ISR 唤醒。避免 Arduino C3 单核 `loopTask` 每 2 秒主动休眠 5 tick 造成周期性掉样；该问题已在首轮实机测试定位并修正。
- 初始化读回关键配置。连续 3 次采集失败后重新初始化；每秒发送状态。未检测到器件时仍能收到状态并再次尝试初始化。

## 40 字节小端帧

所有设备→PC 帧固定 40 字节。无文本日志穿插；启动 ROM 可能先输出文本，接收端必须按 magic + CRC 自动恢复同步。

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | char[4] | `IMU1` |
| 4 | u8 | version = 1 |
| 5 | u8 | type：1 样本，2 同步响应，3 状态 |
| 6 | u16 | flags |
| 8 | u32 | 样本序号；同步响应为 nonce |
| 12 | u64 | device_us：开机以来的微秒；样本使用 DRDY 中断时间 |
| 20 | 16 bytes | 按 type 定义的负载 |
| 36 | u32 | IEEE CRC32，初值 0xffffffff、反射多项式 0xedb88320、最终取反，覆盖前 36 字节；等同 `zlib.crc32(packet[:36])` |

### type = 1 样本

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 20 | i16[3] | accel x/y/z，MPU 原始坐标 |
| 26 | i16[3] | gyro x/y/z，MPU 原始坐标 |
| 32 | i16 | 温度：`raw / 340 + 36.53` °C |
| 34 | u16 | 累计 dropped 的低 16 位；做模 65536 差分 |

flags 位：`0x01 VALID`，`0x02 INTERRUPT_TS`，`0x04 POLLED`，`0x08 I2C_ERROR`，`0x10 SENSOR_OK`，`0x20 OVERRUN`，`0x40 STALE`（状态帧：超过 10 个采样周期未取得新样本）。正常中断样本 flags = 0x13。处理姿态前应要求 `VALID | SENSOR_OK`；遇 `POLLED / OVERRUN` 增大时序不确定性。序号对观测到的每个 DATA_RDY 递增，包括被覆盖 / I2C 读取失败 / USB 丢弃的样本；按模 2^32 判断缺帧，时间倒退视作 MCU 重启并清空时钟拟合。超过 1 秒没有新数据将重试初始化。

MPU→camera 的右手坐标变换是 `[x_cam,y_cam,z_cam] = [y_imu,x_imu,-z_imu]`，加速度和角速度都使用这个旋转。位置 `[0,0.022,-0.015]` 米用于扣除 IMU 杠杆臂产生的切向 / 离心加速度；图像仍然围绕相机光心做旋转重投影，不能靠 MPU6050 二次积分宣称可靠的位置跟踪。

### 同步命令与 type = 2 响应

PC→device：8 字节 `SYNC` + nonce u32 小端。

响应沿用固定帧：offset 8 = nonce，offset 12 = 命令收齐时 MCU receive_us，offset 20 = 回包构造时 MCU send_us (u64)，offset 28…35 = 0。PC 在写命令前记录 t0，在收到整包后记录 t3，MCU 时间 t1 / t2 转纳秒。

`RTT = (t3 - t0) - (t2 - t1)`，`host_minus_device = ((t0+t3) - (t1+t2))/2`。保留短 RTT 样本更新偏移 / 漂移，拒绝 USB 调度排队造成的长 RTT 离群值。最短 RTT 仍包含不对称延迟，不等于绝对同步精度，也不是相机曝光延迟。长时间运行需要滚动拟合 MCU/host 时钟斜率；诊断脚本仅报告最短 RTT 偏移估计。

PC demo 每 100 ms 发起一次异步 SYNC（约 400 B/s 的响应），按 nonce 保存最多 2 秒的在途请求，迟到响应不会误用新请求的发送时刻。至少三个有效 round trip 后启用同步样本，使用滚动 10 秒最短 RTT 筛选；已建立时钟的偏移单次最多调整 0.25 ms。`syncUncertaintyMs` 包含该次 RTT 的一半和剩余偏移修正量，是通信时序不确定性提示，不包含传感器 DLPF / 光学延迟。

Windows 接收采用 `FILE_FLAG_OVERLAPPED`、`EV_RXCHAR` 事件唤醒与非阻塞 `ReadFile` drain，空闲时不再 `sleep(1)` 轮询，发 SYNC 也不会阻塞样本接收。Linux 使用 `poll()`。每个收到的有效样本仍按 MCU 时间顺序更新跟踪器，不因渲染低频而遗漏角速度历史；下一次读取立即继续取内核队列。`receipt_time` 是应用取到完整包的时刻，不是 USB 控制器硬件时间戳。

诊断包含 `transportAgeMs = receipt_time - mapped_sample_time`、最新接收时间、读批次数 / 大小、接收间隔、SYNC 拒绝次数和映射到未来的样本数量。估计年龄可能因为 USB 双向不对称而为负，程序保留该现象，不逐样本钳位到收包时间来掩盖误差。MCU 时间倒退会清空时钟与运动历史，保留已经测得的 gyro bias，避免跨重启积分。

### type = 3 状态（1 Hz）

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 20 | u8 | WHO_AM_I（应为 0x68） |
| 21 | u8 | I2C 地址 |
| 22 | u16 | 配置采样率 Hz |
| 24 | u32 | 累计 I2C 错误次数，包括初始化时不存在地址的探测 |
| 28 | u32 | 累计 DRDY 中断次数 |
| 32 | u32 | 累计丢弃样本次数 |

状态中的 seq 是当前样本序号，timestamp 是状态生成时间。掉线期间 dropped 可能很大，应比较本次验收区间的增量，不能把开串口前未被接收的历史数据误报为本次丢包。

## 编译、备份、烧录

在项目根目录 PowerShell：

```powershell
py -3.13 -m pip install --target .tools/python platformio esptool
$env:PYTHONPATH = Join-Path $PWD '.tools/python'
$env:PLATFORMIO_CORE_DIR = Join-Path $PWD '.tools/platformio'
py -3.13 -m platformio run -d firmware
py -3.13 -m esptool --chip esp32c3 --port COM3 flash-id
# 按 flash-id 实际容量修改；先备份原固件，以下适用于 4 MiB flash。
New-Item -ItemType Directory -Force artifacts | Out-Null
py -3.13 -m esptool --chip esp32c3 --port COM3 --baud 921600 read-flash 0 0x400000 artifacts/esp32c3-original.bin
py -3.13 -m platformio run -d firmware -t upload --upload-port COM3
py -3.13 tools/imu_probe.py --port COM3 --seconds 20 --stationary --json artifacts/imu_acceptance.json --csv artifacts/imu_samples.csv
```

只让一个进程打开 COM3。端口不存在时先用 `--list` 确认；若芯片处于下载模式，按一次 RESET。首次无法进入下载模式时，按住 BOOT、按下并放开 RESET，再放开 BOOT。不得同时将其他应用的串口监视器保持打开。

`tools/imu_probe.py --self-test` 验证分包 / CRC / 噪声恢复。硬件通过要求：WHO_AM_I 正确、采样率配置值 ±3%、中断样本 >99%、无 CRC 错误、无序号缺失 / 新增设备掉样 / 新增 I2C 错误、有时钟响应。`--stationary` 另要求平均重力模长在 0.8–1.2 g；运动时不要启用该项。

## 2026-10-07 实机验收（首版 500 Hz）

已对当前 ESP32-C3 rev0.4 / 4 MiB XMC flash 完成原固件全量备份、烧录与哈希验证。20 秒收到 9983 个样本，实测 499.1165 Hz，序号缺失 / CRC 错误 / 新增掉样 / I2C 错误均为 0，100% 使用 INT 时间戳，WHO_AM_I = 0x68。200 次同步最短 RTT 0.225 ms；最短 RTT 偏移下 USB 传输年龄估计中位 1.1795 ms、p99 1.8051 ms，这不是光学端到端延迟且不含传感器滤波延迟。

原始静止重力模长约 0.924 g、角速度模 RMS 2.166 °/s，说明出厂偏置不能当作已经标定；主机启动时需估计 gyro bias，后续做加速度多姿态标定。证据：`artifacts/imu_acceptance.json`、`artifacts/imu_samples.csv`。原固件备份为 `artifacts/esp32c3-original.bin`；哈希见 `artifacts/esp32c3-backup.json`。合并烧录镜像 `artifacts/esp32c3-imu-500hz.bin` 从 flash offset 0x0 写入，元数据见 `artifacts/firmware_build.json`。COM3 已关闭，主程序可打开。

## 1 kHz 升级与重连验收

后续已实际烧录默认 1000 Hz 固件并完成写入哈希校验；合并镜像 `artifacts/esp32c3-imu-1000hz.bin` 从 offset 0x0 写入，SHA256 在同名 `.sha256.json`。12 秒独立采样收到 11978 包，实测 998.054 Hz，采样时间间隔中位 / p99 均为 1002 µs；该区间内序号缺失、CRC、I²C 和新增设备掉样均为 0，全部使用中断时间戳。估计传输年龄中位 0.575 ms、p99 1.055 ms，最短同步 RTT 0.215 ms。该时间不含约 2.8 ms 的陀螺仪滤波延迟，也不是光学端到端延迟。

完整双窗口预览运行约 166 秒时，IMU 约 998 Hz，CRC 为 0，但累计出现 23 个序号缺失；不能把短时零丢样外推成长时间零丢样。关闭串口 10 秒 / 3 秒后分别重开并采样 6 秒，两次均恢复约 998 Hz；第二次出现 2 个序号缺失及新增设备掉样，严格零丢样检查未通过。证据是 `optimization_imu1000.json`、`optimization_live.csv`、`optimization_reconnect1.json`、`optimization_reconnect2.json`。

新增主机累计 `overrunPackets` / `polledPackets` 用于区分收到的采集覆盖标志与轮询回退。它们统计标志包数，不是实际缺失样本数；带覆盖标志的包本身也可能被丢弃。当前还不能将少量掉样确定归因于 I²C 采集调度或 USB TX 容量，因此未据此继续改变采样率、滤波或队列大小。

## 参考

- [TDK/InvenSense MPU-6000/MPU-6050 官方寄存器手册](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf)
- [Espressif 原生 USB CDC 配置](https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/cdc_dfu_flash.html)
- [Espressif HW CDC 示例](https://github.com/espressif/arduino-esp32/blob/master/libraries/ESP32/examples/HWCDC_Events/HWCDC_Events.ino)
- [固定 Arduino ESP32 2.0.17 HWCDC 实现](https://github.com/espressif/arduino-esp32/blob/2.0.17/cores/esp32/HWCDC.cpp)
- [Microsoft WaitCommEvent 与 OVERLAPPED 事件](https://learn.microsoft.com/en-us/windows/win32/api/winbase/nf-winbase-waitcommevent)
- [Microsoft COMMTIMEOUTS 非阻塞读取语义](https://learn.microsoft.com/en-us/windows/win32/api/winbase/ns-winbase-commtimeouts)
- [ESP32-C3 数据手册及启动配置脚](https://documentation.espressif.com/esp32-c3_datasheet_en.html)
