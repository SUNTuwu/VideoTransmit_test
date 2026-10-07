# 鱼眼镜头标定

本工具标定镜头几何参数，和相机–IMU 时间差标定是两件事。输出与当前 Vulkan shader 相同的 OpenCV fisheye 角度多项式，固定 skew=0：

`theta_d = theta * (1 + k1*theta^2 + k2*theta^4 + k3*theta^6 + k4*theta^8)`

## 启动采集

在项目根目录运行。准备 **9×6 个内角点**的棋盘（即 **10×7 个黑白方格**），下面假定每格实际边长 **25 mm**：

```powershell
.\scripts\calibrate_fisheye.ps1 -Profile Detail -Cols 9 -Rows 6 -SquareMm 25
```

当前 Detail 会从 `config/detail.cfg` 读取原生输入尺寸 2592×1944 和请求帧率。脚本先正常关闭本项目的演示窗口，释放相机，然后打开原始画面。它不打开 IMU，不复位 USB 设备。如果相机无法打开且重新启动仍无效，请手动插拔；工具不会替你执行设备复位。

板子尺寸不同，必须修改 `-Cols/-Rows/-SquareMm`。列/行是**内角点数量**，不是方格数量。固定曝光下板子太暗时增加照明，避免运动拖影。请用平整硬板，棋盘四周保留白边，尽量不要用显示器代替实体棋盘。

1. 将完整棋盘放入画面，停稳后按 **空格**；自动检查角点、模糊、过小棋盘及近似重复姿态，合格帧以原生分辨率无损 PNG 保存。
2. 每次变换棋盘位置、距离和倾斜方向。收集 **20–35 张**，覆盖中心、左、右、上、下及可见边缘；不要只平移正对相机的板子。默认至少 15 张不同姿态。
3. 按 **C** 拟合并结束。检测和求解可能需要数秒。按 **Esc** 或关闭窗口只保留采集图片，不修改配置。

默认结果：

- 图片：`artifacts/fisheye-UTC时间/board-*.png`，同目录 `capture.json` 记录模式和棋盘尺寸。
- 质量报告：`config/lens-detail.json`，包括每张图误差、剔除项、覆盖度、实际观测角度及模型外推提示。
- **只有质量检查通过才写** `config/lens-detail.cfg`；失败返回退出码 2，原有配置保留。

相机设备号按 OpenCV 后端枚举，可能与演示程序不同；请确认预览中确实是 JR1300。可指定 `-Device 1`；默认 DirectShow，打开失败可试 `-Backend msmf`。若相机实际协商出的分辨率不同，工具会退出，不会默默用低分辨率覆盖该模式的标定。

## 打印棋盘和离线重算

生成 SVG 棋盘，不打开相机、不关闭正在运行的演示：

```powershell
.\scripts\calibrate_fisheye.ps1 -MakeBoard artifacts/chessboard-9x6-25mm.svg -Cols 9 -Rows 6 -SquareMm 25
```

文件包含白边，尺寸 275×200 mm，可按横向 A4 **100% 实际尺寸**打印（打印机不可用“适应页面”缩放）。打印后用尺确认每格尺寸，以实际值传入 `-SquareMm`；将纸平整粘到硬板上。

采集结束后，可离线重算，无需再次占用相机。替换下例时间目录：

```powershell
.\scripts\calibrate_fisheye.ps1 -Profile Detail -Cols 9 -Rows 6 -SquareMm 25 -Images artifacts/fisheye-20261007T120000Z
```

也可直接调用 Python，用带引号的图片通配符或多个目录：

```powershell
py -3.13 tools/calibrate_fisheye.py --images "artifacts/my-board/*.png" --cols 9 --rows 6 --square-mm 25 --output config/lens-detail.cfg
```

依赖仅用于标定工具，不影响 C++ 演示：

```powershell
py -3.13 -m pip install numpy opencv-python
```

## 验收和加载

默认总重投影 RMS 不超过 1 像素、单张不超过 1.5 像素；最多剔除 20% 的异常视图，且保留视图不得少于规定数量。还会拒绝覆盖范围不足、没有足够倾斜、数值异常和映射多项式折返的结果。误差低不等于整个 210° 视场都准确：报告中的误差来自参与拟合的角点，不是独立光学真值。

默认拟合 k1、k2，并固定 k3、k4=0，减少边缘外推过拟合。采集覆盖充分后可用 `-FitOrder 4` 拟合四项，并比较报告、边缘直线与动态补偿效果，不要仅凭训练 RMS 更小就采用。

演示启动脚本自动加载同档位 `config/lens-detail.cfg`。也可以明确叠加配置；镜头配置只有几何字段，不改变亮度、预测时间、输入输出分辨率或相机延迟：

```powershell
.\scripts\run_demo.ps1 -Profile Detail
# 直接运行时：镜头配置放在默认配置和档位配置之后
.\build\imu_fisheye.exe --config config/default.cfg --config config/detail.cfg --config config/lens-detail.cfg --config config/latency-detail.cfg
```

完成镜头标定后建议重新进行相机–IMU 时间标定，再启动演示：

```powershell
.\scripts\calibrate_latency.ps1 -Profile Detail -Seconds 20
.\scripts\run_demo.ps1 -Profile Detail
```

## 裁切 210° 鱼眼和分辨率

- JR1300 标称 210°，对应配置半角 `theta_max_deg=105`；这只是允许的角度范围。当前 GPU 用 `atan2` 支持超过 90° 的光线，而 OpenCV 标准棋盘格模型主要约束镜头前半球。**普通棋盘标定不能确认背向边缘的 180–210° 全部准确**；工具报告实际观测到的最大角度，对外推明确提示，并检查至指定半角的多项式是否单调。如映射折返，补充边缘姿态、采用二阶拟合或有依据地减少 `-ThetaMaxDeg`，不要强行接受失败结果。
- 不要先剪掉黑边再标定。角点、主点、焦距都必须使用整张原生图片的像素坐标。切边鱼眼光学圆可能超出图像上下边界，不能把短边一半当成有效半径。
- `valid_radius=0` 默认关闭人工圆形掩膜，保留图像矩形边界检查；工具不会把黑色场景误当镜头边界。若已量出以拟合主点为圆心的有效光学半径，可用 `-ValidRadius 像素数`，单位是该次标定的原生像素，半径允许超出图像短边的一半。
- 输出保存 `calibration_width/height`，演示对同一传感器画幅的纯缩放自动缩放内参。但相机的不同分辨率模式可能有不同裁切，**不能仅凭宽高比例认定同一内参有效**。Detail / Balanced / Fast / MaxSource 默认各写各的 `lens-档位.cfg`；同一个离线输入批次不允许混合分辨率。

模型和 API 依据：[OpenCV fisheye 官方文档](https://docs.opencv.org/4.11.0/db/d58/group__calib3d__fisheye.html)。
