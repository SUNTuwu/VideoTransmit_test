# IMU 鱼眼低延迟图传 Demo

ESP32-C3 + MPU6050（固件支持 500 / 1000 Hz）→ USB 异步接收 → 零偏估计 / 角速度 → 每张源图独立的球面速度场 → Vulkan 单次鱼眼去畸变 / 重投影。JR1300 USB 相机独立采集，当前默认高清档：2592×1944 输入（请求 30 fps、新版短时实测约 30 fps）、2560×1920 输出、90°水平视野、120 Hz 有界提交（屏幕仍为 60 Hz）。真实验收见 [docs/acceptance.md](docs/acceptance.md) 和 [高清档记录](docs/resolution.md)。

## Windows 快速运行

```powershell
powershell -ExecutionPolicy Bypass -File scripts/build.ps1
powershell -ExecutionPolicy Bypass -File scripts/run_demo.ps1
# 应用手动短曝光与手动增益再预览（5 ms 请求量化到 3.90625 ms）
powershell -ExecutionPolicy Bypass -File scripts/run_short_exposure.ps1
# 仅保留补偿窗口，关闭原始相机对照预览：
powershell -ExecutionPolicy Bypass -File scripts/run_short_exposure.ps1 -NoRawPreview
# 解除渲染提交率限制（屏幕仍按自身刷新率显示）
powershell -ExecutionPolicy Bypass -File scripts/run_short_exposure.ps1 -Uncapped
# 其他档位：
powershell -ExecutionPolicy Bypass -File scripts/run_demo.ps1 -Profile Balanced
powershell -ExecutionPolicy Bypass -File scripts/run_demo.ps1 -Profile Fast
# 不接硬件也能检查 Vulkan、裁剪和补帧：
powershell -ExecutionPolicy Bypass -File scripts/run_demo.ps1 -Synthetic -Validation -Seconds 10
```

本机依赖安装到已有 MSYS2 mingw64：GLFW、Vulkan headers/loader/validation、shaderc、Eigen；构建脚本将其 bin 放在 PATH 首位，避免其他 SDK 的 DLL 干扰 g++。首次缺依赖使用 `scripts/build.ps1 -InstallDependencies`。显示窗口 SPACE 开关补偿，R 开关预裁剪，B 重新标定零偏，ESC 退出。启动或按 B 后必须静置至少 2 秒再转动；这是显式静止假设，六轴 IMU 本身无法区分慢速恒定 yaw 与零偏。标定完成后不会把慢速转头持续误学成零偏。标题显示帧率、GPU 时间和 `WARP ON` / `WAIT IMU`。

`build/imu_fisheye.exe --help` 列出参数。串口默认 COM3；相机按外接 `Usb HDCamera` 名称 / VID 筛选，避免误开笔记本内置摄像头。相机的真实模式和帧率用 `build/camera_probe.exe --list` 查看。需要更改端口、设备编号和输出尺寸可直接传参。

| 启动档位 | 相机请求 | 输出 | 显示提交目标 |
|---|---|---|---|
| Detail（默认） | 2592×1944 / 请求 30 fps，新版短时实测约 30 fps | 2560×1920 | 120 Hz |
| MaxSource | 4032×3024 / 10 fps | 2560×1920 | 60 Hz |
| Balanced | 2592×1944 / 30 fps | 1280×960 | 60 Hz |
| Fast | 640×480 / 优先最高帧率 | 640×480 | 60 Hz |

实时姿态每次显示都由最新 IMU 计算，相机 10 fps 不会限制重投影到 10 fps。`--max-frame-age-ms` 默认 500，仅控制保留图像超时；IMU 短时预测仍限制在 100 ms 以内。图像自身运动、曝光拖影和新出现的遮挡仍需要真实新帧。窗口标题和 CSV 显示实际 framebuffer 尺寸，手动调整窗口会改变输出像素数。

## 鱼眼镜头标定与新版低延迟运行

```powershell
# 9x6 是内角点数量；SquareMm 是打印后实际测量的格长
powershell -ExecutionPolicy Bypass -File scripts/calibrate_fisheye.ps1 -Profile Detail -Cols 9 -Rows 6 -SquareMm 25
# 新版默认120 Hz提交，T可切换60/120/180；保留最近实机微调值启动
powershell -ExecutionPolicy Bypass -File scripts/run_demo.ps1 -Profile Detail -RenderHz 120 -PredictionMs 15 -Brightness 4
```

标定窗口空格保存一张，收集20–35张不同位置/倾斜棋盘，C求解，Esc保留图片退出。合格结果写入 `config/lens-detail.cfg`，demo及时间标定脚本自动加载。完整打印、离线重算、设备选择及210°边缘限制见 [鱼眼标定说明](docs/fisheye-calibration.md)。新版相机链路改变后，应重新做下面的时间标定；旧208 ms不能假定仍适用。镜头标定可以后续再做。

## 单独标定相机与 IMU 时间

```powershell
# 对 Python3.13 安装标定工具依赖（仅离线工具需要 OpenCV）
py -3.13 -m pip install numpy opencv-python
powershell -ExecutionPolicy Bypass -File scripts/calibrate_latency.ps1 -Seconds 20
# 打开交互标定：先预览，准备好后按回车开始录制，结束后自动恢复预览。
powershell -ExecutionPolicy Bypass -File scripts/calibrate_latency.ps1 -Profile Detail -Seconds 20 -Interactive
```

工具使用与主程序相同的 Media Foundation/V4L2 采集路径。开始静止 2 秒，然后整体拿起相机与 IMU，做 5–8 次清晰的左右、上下转动，避免平移；不能单独动 IMU。先根据第一次运动跳变估计差值，再比对运动曲线，拒绝低纹理、无运动或模糊多峰结果。通过后生成对应档位的 `config/latency-detail.cfg`（或 balanced / fast），启动脚本只加载匹配档位的结果，避免误用原 640×480 模式的延迟。详情见 [docs/calibration.md](docs/calibration.md)。

未完成标定时 `camera_latency_ms=35` 只是暂定值。时间同步 RTT、画面收到后的年龄、GPU 时间均不是端到端 motion-to-photon 延迟；后者还包含曝光、解码、操作系统显示合成和屏幕扫描，必须另用高速摄影 / 光电法验收。

当前使用手动标称 3.90625 ms 曝光、增益 15；短曝光下已重新标定，Detail 档最新有效图像时差从 `config/latency-detail.cfg` 加载。亮度比较、控制命令和限制见 [曝光试验记录](docs/exposure.md)。1 kHz IMU、球面速度补偿及异步 GPU 的实测见 [优化验收记录](docs/optimization.md)。

默认同时打开独立的 `RAW CAMERA` 原始相机窗口：完整显示解码后的鱼眼画面（包括黑边），只做等比例缩放和相同的显示亮度调整，不做去畸变、IMU 补偿或补帧。它共用主窗口的相机采集，按新相机帧更新；主窗口默认以 120 Hz 为目标重投影，屏幕刷新率不变。原始窗口默认不超过 960×720，可拖动和调整大小。关闭它不影响主窗口，按 **V** 可重新打开；原始窗口中的 **ESC** 只关闭原始窗口，主窗口中的 **ESC** 退出程序。对照窗口会增加整帧 GPU 上传和绘制开销，测量单窗口性能或在嵌入式平台运行时可用 `--no-raw-preview` / 脚本 `-NoRawPreview` 关闭。

补偿预览左上角显示 `BRIGHT`（画面亮度）、`CAM AGE`（源图拍摄到收到的估计时差）、`PRED`（预测提前量）、`GAIN`（相机硬件增益）和 `MODE`（补偿解算方式）。默认使用 **2 ATTITUDE 姿态角方式**。单击任一预览使窗口获得键盘焦点后：

| 快捷键 | 调整内容 | 每次变化 |
|---|---|---:|
| ↑ / ↓ | 画面亮度倍率，范围 0.25–16 | ±0.25 倍 |
| ← / → | 相机时间偏移，范围 0–500 ms | ±5 ms |
| Shift + ← / → | 显示姿态预测提前量，范围 0–100 ms | ±5 ms |
| − / ＋（也支持 `=` 和小键盘） | 相机硬件增益，当前设备范围 0–15 | ±1 档 |
| V | 打开 / 关闭原始相机对照窗口 | — |
| T | 按 60 → 120 → 180 → 60 Hz 切换有界渲染提交率 | — |
| U | 当前目标节拍 / 解除渲染提交帧率限制 | — |
| 1（含小键盘） | 切换到球面角速度方式 `VELOCITY` | — |
| 2（含小键盘） | 切换到原姿态角方式 `ATTITUDE`（默认） | — |

长按会连续调整。画面亮度只是 GPU 对 RGB 的倍率，不会延长曝光，也不会恢复已经丢失的暗部细节。`CAM AGE` 用于查找源图的历史姿态，**不会增加等待时间**；`PRED` 才是向未来预测。窗口标题必须显示 `WARP ON`，延迟参数才会实际影响姿态补偿。硬件增益异步应用，画面上的 `GAIN` 是已读回值；等待或错误状态显示在标题。

微调在本次运行实时生效，每秒写入 CSV；不把主观微调冒充新标定。可用 `--brightness 3.75 --camera-latency-ms 217 --prediction-ms 8` 在下次启动复现数值；配置文件对应 `brightness_gain`、`camera_latency_ms`、`display_prediction_ms`。

模式切换立即生效，不重置零偏、时钟或运动历史，也不改变亮度和延迟参数。画面及标题显示当前模式，CSV `warp_mode` 记录 1 / 2。可用 `--warp-mode velocity` 或 `--warp-mode attitude` 指定启动方式；所有启动脚本默认恢复姿态角。两种方式都需要 `WARP ON` 才实际补偿。

当前默认 **BRIGHT=5.00X、PRED=30 ms**。5.00X 是 RGB 亮度倍率；30 ms 是用户摇晃调优值，尚未经过光学显示时间测量。可继续用原有快捷键微调。

## 实现与坐标

- MPU 接线 SDA=GPIO8、SCL=GPIO9、INT=GPIO10；串口协议、烧录、原固件备份见 [docs/imu_protocol.md](docs/imu_protocol.md)。
- 相机右手系：+X 右、+Y 下、+Z 镜头朝外。`R_cam_imu=[[0,1,0],[1,0,0],[0,0,-1]]`。杠杆臂 `(0,0.022,-0.015)` m 用于加速度中的旋转离心 / 切向分量修正；画面重投影只补旋转。
- 模式 2（默认）恢复原姿态角路径，内部使用四元数避免欧拉角奇异点：在同一份历史中获取源图姿态和显示目标姿态，计算 `R = (q_source.conjugate() * q_target).toRotationMatrix()`。源图时刻是 `receipt_time-camera_latency`，显示目标是 `now+prediction`；包含 EKF 的姿态修正，并保留最新角速度短时预测。
- 模式 1 使用独立卡尔曼输出的角速度估计，积分球面速度场 `dr/dt = ω × r`，使用保半径的隐式中点法（Cayley），不读取累计绝对姿态角或四元数。历史段使用各 IMU 时刻的估计角速度，未来段使用最新估计值常速外推。每张源图从自身时刻重新建立参考，GPU 将相同的三基向量映射应用到所有视线；球半径在投影中抵消。滤波响应和角速度零偏仍会带来误差，不能宣称完全无漂移。
- 两种模式共用 MCU / 主机时钟对齐、EKF 零偏和不确定性估计。模式 2 保持最新原始读数减零偏的短时预测；模式 1 的独立速率 KF 滤波原始角速度，查询历史 / 未来时统一扣除当前零偏。其滤波状态不参与模式 2 的姿态、安装偏移修正或重力更新。模式 1 更平滑但可能更滞后：指定 1 kHz 合成阶跃中约 15 ms 达到 90%；详情见 [角速度估计与采样率](docs/kalman-rate.md)。
- 单个输出像素：针孔视线 → 所选模式的目标到源图映射 → 鱼眼 `atan2` 和四项多项式 → 双线性采样。一遍 fragment shader 同时完成去畸变与补偿，无需先遍历原始鱼眼黑边。这里镜头投影的 `atan2` 用来确定光学采样位置。
- 捕获线程保留最新原帧；主窗口直接把 ROI 各行复制到持久 staging，省去临时裁剪向量。独立上传 command/fence 允许 CPU 计算与 GPU 传输重叠；同一 GPU 队列用屏障保证纹理读写顺序，最多一个绘制和一个上传在途。先等待 / 获取显示图像，再读取最新 IMU 速度场并提交绘制；若等待期间突然转动越出 ROI，则补传完整源图保护边缘。
- `--uncapped` 或脚本 `-Uncapped` 解除 CPU 的有界节拍限制，也可按 U 切换。窗口标题的 `submit ... fps` 是渲染提交率，不是屏幕刷新率；MAILBOX 支持时优先保留最新呈现内容，不通过增加旧帧队列来提高占用率。此模式用于低延迟 / 性能测试，会增加功耗；Detail 默认使用 120 Hz 有界节拍，其他档位按配置；`-RenderHz 60` 可比较原节拍。原始对照窗口只随相机新帧更新。
- 输出重投影不能生成新曝光内容、恢复遮挡或补偿物体自身运动。没有磁力计的 MPU6050 绝对航向不可观，短时间相对旋转可用，长期 yaw 会漂移。平移跟踪不靠两次积分假装实现。

`config/default.cfg` 支持标定分辨率、`fx/fy/cx/cy`、OpenCV fisheye `k1..k4`、`theta_max_deg`、有效圆半径和视野角。默认等距投影和图像水平直径估算仅用于演示；210°有切边镜头必须标定后评价边缘几何质量。

## RK3588 与双鱼眼边界

Vulkan 1.0 基础图形管线，无 CUDA、专有 NVIDIA 扩展、geometry shader 或 compute subgroup 依赖；Linux 已提供 V4L2 路径（YUYV/MJPEG）与 libjpeg 解码，尚未在 RK3588 实机验证：

```bash
sudo apt install build-essential cmake ninja-build libvulkan-dev libglfw3-dev libeigen3-dev glslc libjpeg-dev
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build -j3
ctest --test-dir build --output-on-failure
./build/imu_fisheye --port /dev/ttyACM0
```

目前 USB 解码和 ROI 行复制在 CPU；Windows 保留解码器 BGRA 字节并复用相机缓冲，色序由 Vulkan image view 映射，零偏滤波和三个基向量的速度流映射也在 CPU（小状态计算不适合为此增加 GPU 往返）。目标 RK3588 应进一步改成 V4L2/MPP + DMA-BUF 导入 NV12，shader 直接采 Y/UV，实现少拷贝；需按实际驱动扩展能力落地，当前不宣称零拷贝。渲染设计见 [docs/rendering.md](docs/rendering.md)。

本版仅一个鱼眼，球心为该相机光心。双鱼眼扩展限定两个相机、间距≤30 cm，公共球心取两光心中点；可把各镜头外参、源图时间、畸变参数分别传入同一球面方向采样，按有效视野选镜头并混合接缝。无深度时有限距离物体的视差无法靠同球投影消除，不能保证近物体无接缝。

## 官方参考

- [TDK MPU6050 寄存器表](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf)
- [Espressif C3 USB / 启动配置](https://docs.espressif.com/projects/esptool/en/latest/esp32c3/advanced-topics/boot-mode-selection.html)
- [GLFW Vulkan 支持](https://www.glfw.org/docs/latest/group__vulkan.html)
- [Khronos Vulkan 规范](https://registry.khronos.org/vulkan/)
