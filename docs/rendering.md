# Vulkan 鱼眼重投影实现与验收

`app/renderer.cpp` 使用 Vulkan 1.0，GLFW 负责窗口和表面。GPU 每个显示周期只绘制一个覆盖输出窗口的三角形；片元着色器把**去鱼眼畸变、预测姿态旋转、取样裁剪**合并为一次纹理取样。输入帧没有更新时不会上传纹理，但仍可用最新预测姿态重新绘制。这是基于旋转的补帧，不会恢复遮挡区域，也不会生成场景物体自身的运动。

## 像素与旋转约定

源相机、目标虚拟相机均使用 `+X` 向右、`+Y` 向下、`+Z` 向镜头前方。RGBA 图像第一行是顶部，内参以完整源图像像素坐标定义，整数坐标指像素中心。

`RenderParams::target_to_source` 是 **row-major** 3×3 矩阵：

```text
ray_target = [(2u-1) tan(hfov/2), (2v-1) tan(hfov/2) output_height/output_width, 1]
ray_source = R_target_to_source * ray_target
R_target_to_source = relative_attitude(source_time, target_time) // default: key 2
// or velocity_flow(source_time, target_time) with key 1
theta = atan2(length(ray_source.xy), ray_source.z)
theta_d = theta * (1 + k1 theta² + k2 theta⁴ + k3 theta⁶ + k4 theta⁸)
pixel_full = [fx, fy] * ray_source.xy * theta_d / length(ray_source.xy) + [cx, cy]
pixel_roi = pixel_full - [roi_x, roi_y]
```

默认模式 2 使用原来的姿态路径：同一历史快照下计算 `(q_source.conjugate()*q_target).normalized().toRotationMatrix()`，等于 `transpose(R_world_from_source) * R_world_from_target`。模式 1 从源图时刻重新积分球面速度场 `dr/dt = ω × r`，用保半径的隐式中点法得到三个基向量的映射，传给上述矩阵；该模式不查询累计绝对姿态。模式 1 的历史段和未来段均使用独立速率 KF 的估计输出减当前零偏，模式 2 的未来段保持最新原始角速度减零偏。二者时间边界相同，历史无效或断流时关闭补偿。光学投影中的 `theta` 仍用于查找鱼眼像素。

HUD 的 `MODE 1 VELOCITY` / `MODE 2 ATTITUDE` 与 CSV `warp_mode` 对应。为保持 128 字节 push constants，`texture_params.z` 存储整数标志：bit 0 表示 sRGB swapchain，bits 1–2 表示模式；颜色编码仅检查 bit 0，模式不影响原图窗口或采样颜色。

`atan2` 保留大于 90° 的入射角，适用于名义 210° 视场的鱼眼；不能使用 `atan(r/z)`。光轴处使用有限除数避免除零。`theta_max_radians` 默认约 105°；可选 `valid_radius_pixels` 限制以主点为圆心的有效成像半径。实际切边形状还受源图像边界限制，默认模型不替代标定。

着色器每个输出像素仅做一次双线性纹理取样。超出入射角、可选有效圆或当前 ROI 的像素直接输出黑色。ROI 坐标处通过 `(pixel_roi + 0.5) / texture_allocation_size` 对齐纹素中心，防止裁剪产生半像素偏移。

## 为什么没有先生成整张去畸变图

例如输入 1280×960、输出 640×480，最终只需要计算 307,200 个输出像素。对整张鱼眼图去畸变后再裁剪会产生无用的中间图、显存读写与黑边计算；这里直接反向查询所需源像素。最终输出内仍然必须计算的像素数量由输出分辨率决定，提前裁剪源图不能再减少这部分开销。

CPU 预测器可保守估计带运动裕量的源 ROI，仅上传这个区域。纹理与映射 staging buffer 仍按完整源尺寸分配一次，避免 ROI 随预测变化时反复申请显存。ROI 被放到纹理左上角；实际 ROI 的原点、宽高随绘制参数传入，纹理未更新部分永远不会被有效取样。稳定时缩小 ROI 节省 USB 解码后的拷贝/上传；运动不确定性增大时应扩大 ROI；若无法保证覆盖则回退完整图像。这个渲染器不对 CPU 预测器给出的 ROI 充分性作假设。

当前 USB 解码和 RGBA 整理仍在 CPU；不是零拷贝实现。是否启用预裁剪，应比较裁剪 CPU 时间、实际上传字节量和 GPU 时间，不应只依据理论面积比例。

## 同步、延迟与诊断

- 最多一个绘制提交和一个上传提交在途，各自拥有 command buffer 与 fence，共用一个 Vulkan graphics queue。上传不等待前一绘制的 CPU fence；队列中的图像 barrier 保证旧画面采样结束后才能覆盖纹理，上传结束后新绘制才能采样。没有通过增加旧姿态绘制队列来提高利用率。
- `upload_roi()` 从原始 RGBA 的指定行距直接拷贝所需 ROI 到持久 staging，省去临时裁剪向量和第二遍 CPU 拷贝，随即异步提交 GPU 上传。CPU 随后可同时计算姿态与绘制参数。staging 只等待上一上传结束，纹理尺寸改变时才同时等待旧绘制与上传以安全更换资源。
- `prepare_frame()` 等待旧绘制并提前获取交换链图像；主循环随后读取最新 IMU，再调用 `render()`，后者复用已获取图像。这样将 fence/acquire 等待移到最后一次姿态采样之前。可选 nonblocking 模式在交换链或旧绘制繁忙时返回 false，保留最新帧策略。驱动的 present 调用仍可能阻塞。
- 正常运行不调用 `vkDeviceWaitIdle`；只有窗口尺寸变化和退出时等待设备空闲。`wait_for_frame()` 保留用于诊断和兼容调用。
- 默认优先 MAILBOX，其次 IMMEDIATE，最后 FIFO。IMMEDIATE 可出现撕裂；选择不等于测得了屏幕端到端延迟。驱动、桌面合成器、扫描输出仍可能排队。
- 显示完成 semaphore 按交换链图像分配，避免只等待图形 fence 却过早复用显示引擎仍在使用的 semaphore。交换链图像重获后才复用其 semaphore。
- 如 GPU 队列支持 timestamp，`gpu_ms` 和 `draw_ms` 现在统计绘制 command；分离后的 `upload_gpu_ms` 是最近一次已完成上传的时间，不代表每个补帧都发生上传。新旧版本 `gpu_ms` 统计范围不同，不能直接混用。它们不包含 CPU 摄像头解码、等待 acquire/present、显示器扫描。支持计数器回绕，不依赖 Vulkan 1.2 host query reset。
- `cpu_frame_wait_ms`、`cpu_upload_wait_ms`、`cpu_upload_copy_ms`、`cpu_acquire_ms`、`cpu_present_ms` 是累计 CPU 时间，应以测量区间差值评估阻塞来源；`uploaded_bytes` 是累计实际 ROI 上传字节数。固定 60 Hz 下 GPU 有空闲很正常，验收指标是帧期限、最新 IMU 到提交的时间与这些等待项，而不是刻意运行无用工作占满 GPU。
- 可选 validation layer；`validation_errors` 为 debug callback 收到的错误计数。环境没有 validation layer 时会明确提示并设置 `validation_enabled=false`。
- `request_screenshot("path.ppm")` 只用于诊断。下一帧从交换链读回 RGB PPM 并等待完成，会扰动正常延迟。表面不支持 transfer-source 时该功能明确报错。

## RK3588 迁移边界

渲染部分只要求 Vulkan 1.0、RGBA8 线性采样、128 字节 push constants、图形/显示共用队列；不使用 geometry shader、descriptor indexing、compute-only 特性或扩展同步 API。GLFW 表面可切换到 Linux Wayland/X11，实际需目标镜像提供可用的 Mali Vulkan 驱动。

后续可将相机输入改为 DMA-BUF 导入与硬件解码，减少 CPU RGBA 转换和 staging 拷贝；这依赖目标驱动的外部内存/同步能力，当前实现没有假装支持。双鱼眼可扩展为两个纹理与两组外参：每个输出光线选择或混合一个/两个源镜头。在球面近似下，平移对有限距离物体仍会产生视差；当前单相机只做旋转。

## 本机渲染器验收记录（2026-10-07）

本轮异步上传版本的合成 GPU 验收输出位于 `artifacts/optimization_gpu_reference/`：主窗口 130 次绘制、7 次上传（含初始化黑色纹理），独立 CPU 参考的 11 组场景全部通过，最大 RGB 误差 1/255。新增带 padding 行距的直接 ROI 与紧凑 ROI 输出逐字节一致；在前一绘制提交后上传 ROI 没有调用绘制 fence 等待，实际只上传 1,680,000 字节；连续替换两次输入后显示内容来自最后一次上传。边界错误的 4 组 ROI/stride 被拒绝，亮度变化不会额外上传，关闭直出窗口后主窗口继续绘制。

本轮运行未启用 validation layer，不能将 `validation_errors=0` 解释为验证层检查通过。测试覆盖新上传 fence 与绘制 fence、截图读回、双窗口销毁以及源尺寸变更；本机读回匹配不替代 RK3588 驱动测试或完整同步验证。下方保留首次实现时的验证层记录，其结果不自动覆盖后续改动。

RTX 3050 Ti Laptop GPU、640×480 输出、1280×960 合成输入、MAILBOX：124 次绘制仅提交 3 次纹理上传。开启 Khronos validation layer 后报告 0 个 validation error，截图读回路径也包含在测试中。合成静态测试的最后一帧 GPU 时间约 0.03–0.18 ms，随 GPU 功耗状态变化；这不是摄像头到显示器的延迟，也不能据此推断 RK3588 性能。

用独立 CPU 双线性投影参考检查完整输入、仅 ROI 输入、旋转后 ROI、多项式畸变四种截图，每种检查 952 个位置；RGB 最大误差均不超过 1/255。检查覆盖图像方向、行列矩阵约定、ROI 原点与半像素对齐、畸变多项式。两种裁剪路径有纹理浮点精度带来的 1 级以内量化差异。后续还需真实鱼眼内参、移动时的延迟标定和目标嵌入式 GPU 验收。

可重复的测试源码为 `tests/renderer_smoke.cpp` 和 `tools/test_render_reference.py`；后者只依赖 Python 标准库，不调用生产代码中的投影函数。构建 `renderer_smoke` 后，从项目根目录运行：

```powershell
.\build\renderer_smoke.exe --shaders build/shaders --output artifacts/renderer_test
python tools/test_render_reference.py --input artifacts/renderer_test
```

输出目录包含各组 PPM、`gpu_report.json` 和 `reference_report.json`。默认尝试开启 validation；若要强制要求该层可用，加 `--require-validation`。`validation_enabled=false` 时不能把 `validation_errors=0` 当作经过验证层检查。CPU 比较允许 2/255 的跨 GPU 纹理插值舍入容差，本次实测最大值均为 1/255。首次实现的证据摘要保存在 `artifacts/renderer_acceptance.json`，标明其范围和原始 validation 计数采样位置；本轮应使用上文独立目录中的新报告。

## 参考

- [Vulkan present mode 定义](https://docs.vulkan.org/refpages/latest/refpages/source/VkPresentModeKHR.html)
- [Vulkan 同步与缓存控制](https://docs.vulkan.org/spec/latest/chapters/synchronization.html)
- [Vulkan timestamp 查询示例](https://docs.vulkan.org/samples/latest/samples/api/hpp_timestamp_queries/README.html)
