# 相机与 IMU 时间对齐验收

这一步测量相机图像进入程序时，画面相对于已同步 IMU 时间的有效延迟。
它包含曝光、相机处理、USB 和捕获路径的延迟；不是屏幕的光子输出延迟。
单次拟合只输出一个常数，不能消除滚动快门和每帧曝光变化。

## 当前实测结果（2592×1944）

2026-10-07 录制 `sync-detail-20261007T084120Z`，重新分析后通过：有效相机延迟 **217 ms**，相关性 **0.918**，按真实时间分半的独立估计 **215 / 214 ms**，保守时间精度约 **±20 ms**。已保存 `config/latency-detail.cfg`，只用于当前 Detail 采集模式；这是相机图像相对同步 IMU 的时间差，不是显示端剩余 motion-to-photon 延迟。

首次自动拒绝来自分析器的分半错误：按有效样本数量切半，导致高密度的初始静止帧占据整个人工前半。已改为按真实时间中点切半，并增加每半段至少 20 对、2 秒跨度、12 对有效运动及各自相关性 / 峰值唯一性检查。原拒绝报告保存在 `*.before-time-split.latency.json`，修正后的正式报告是 `*.latency.json`。没有跳过置信度检查；补充的稀疏运动跟踪、单侧运动和两半延迟不一致回归均通过。

启动脚本现默认高清档。请使用 `scripts/calibrate_latency.ps1 -Profile Detail -Seconds 20` 标定高清输入；结果保存为 `config/latency-detail.cfg`。Balanced / Fast 分别保存自己的文件，避免跨分辨率复用时间标定。以下直接运行 exe 的例子仍是原始默认 640×480 路径；要手工标定高清档，需要再加 `--config config/detail.cfg` 并更换输出配置文件名。

## 录制

保持镜头与 MPU6050 固定连接。相机面向光照充足、距离较远、有纹理的静态场景。
不要对着显示器、纯白墙或移动的人。尽量绕镜头中心转动，减少近景视差。

```powershell
build/imu_fisheye.exe --record-sync artifacts/sync01 --seconds 20
```

前 1–2 秒静止，然后做几次幅度约 10–25° 的短促左右转动，间隔长短不同，
再做几次上下转动；最后静止。速度以画面仍有清楚纹理为准，不需要猛烈摇晃。
不应持续匀速转动，也不应只做完全等周期的摆动，因为两者很难唯一确定时间差。
确认程序报告 IMU 时钟已同步；未同步的样本会被分析器拒绝。

录制使用与演示相同的本机捕获后端，保存：

* `PREFIX.frames`：8 字节 `FSEQ0001`、小端 uint32 宽高；每帧由小端 double
  接收秒数、uint64 序号、宽×高灰度字节组成。默认录制灰度为 160×120。
* `PREFIX.imu.csv`：`host_time,mcu_time,receipt_time,gx,gy,gz,ax,ay,az,sequence,synced`。
  `host_time` 是转换到主机时基后的测量时间，`gx,gy,gz` 是相机坐标系 rad/s。

## 分析

仅离线分析需要 Python 包，不影响 C++ Vulkan 演示的依赖：

```powershell
python -m pip install numpy opencv-python matplotlib
python tools/align_latency.py artifacts/sync01 --config config/default.cfg --output config/latency.cfg
```

程序先用启动静置区间估计并扣除原始陀螺仪零偏；启动时已经运动会拒绝标定。
然后跟踪相邻帧的角点，剔除往返跟踪误差大的点，将像素转换为默认等距鱼眼的
球面方向，用迭代 SVD 估计旋转速度。它把每个相机帧间隔内的 IMU 角速度积分，
用 1 ms 步长搜索使视觉速度与 IMU 速度最相关的时间偏移。

**1 ms 是搜索步长，不代表测量精度。** 30 fps 画面的时间分辨率、滚动快门、
曝光、默认鱼眼参数和 MPU6050 内部滤波都会影响误差。JSON 会报告保守的不确定度。
相机的延迟定义为：`有效图像时间 = hostReceiptSeconds - camera_latency_ms / 1000`。

工具始终生成 `PREFIX.latency.json`，安装 matplotlib 后还生成
`PREFIX.latency.png`。仅同时满足运动量、相关性、峰值唯一性和前后半段一致性等
检查时才写 `camera_latency_ms=...` 与 `latency_calibrated=1`。失败时返回退出码 2，
保留现有配置不变；查看 `rejection_reasons` 后重录。静止录像不能标定时间差。

验收建议：独立录制至少 3 次，比较估计值和不确定度。更换分辨率、FPS、曝光设置、
USB 路径或 MPU6050 滤波配置后重新录制。若三次相差较大，先检查曝光自动变化、
时钟同步、光线和纹理，再考虑把固定延迟模型扩展成逐帧估计。

```powershell
build/imu_fisheye.exe --config config/default.cfg --config config/latency.cfg
```

## 镜头标定的衔接

传入 `--config config/default.cfg` 后，分析器读取 `fx,fy,cx,cy`，按配置中的
`calibration_width,calibration_height` 自动缩放到记录灰度图尺寸。配置当前仍是
依据原始照片估计的启动参数，不是标定结果。裁切鱼眼的实际光学圆可超出图像边界。
已有标定工具得到内参后，更新演示配置并保留其标定分辨率即可。

显式 `--fx --fy --cx --cy` 优先于配置文件，单位为 **160×120 记录尺寸** 下的
像素。例如，640×480 标定 `fx=180` 可通过配置自动缩放，或直接传 `--fx 45`。
不提供 `--config` 时保留水平 210° 等距模型及图像中心主点的默认行为。
JSON 的 `intrinsics` 字段记录所用配置路径、标定尺寸、录制尺寸及最终内参。

当前记录器将输入缩放到固定 160×120；640×480 输入保持原始纵横比，其他比例
会被拉伸。更换相机模式时，必须同步更新与该输入画幅对应的内参，不能假设相同
内参可自动适配传感器裁切。录制文件头只保存缩略图宽高，未保存原生像素格式和 FPS。
当前分析器支持与 shader 相同的 OpenCV fisheye k1–k4 模型，使用单调多项式逆解恢复球面射线（包括超过90°的射线），拒绝折返或非有限模型，并过滤有效视场之外的光流点。脚本自动加载同档位 `config/lens-detail.cfg` 等镜头配置，或用 `-LensConfig 路径` 指定；没有镜头标定时使用默认模型。

参考：[OpenCV 稀疏光流 API](https://docs.opencv.org/4.10.0/dc/d6b/group__video__track.html)。
