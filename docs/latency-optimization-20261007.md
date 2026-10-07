# 2026-10-07 延迟优化验收

保留2592×1944输入、2560×1920输出、原图对照窗口、模式2、PRED15 ms、BRIGHT4、CAM AGE208 ms做短时比较。旧版重新启动运行35秒，新版运行45秒；仅统计第5秒之后且WARP ON的每秒快照。不是全帧分布或屏幕光学延迟测试。

| 指标中位数 | 旧版重新启动 | 新版 |
|---|---:|---:|
| 渲染提交率 | 60.00 fps | 119.99 fps |
| 相机实际更新率 | 26.59 fps | 29.87 fps |
| 相机CPU缓冲准备/复制 | 7.77 ms | 1.63 ms |
| GPU绘制 | 1.25 ms | 0.84 ms |
| 最新IMU数据年龄 | 1.33 ms | 1.41 ms |
| IMU速率 | 998.28 Hz | 998.24 Hz |
| 最后运动快照到调用GPU队列提交 | 未记录 | 0.114 ms |

相机CPU路径约减少6.14 ms。GPU时间受时钟/负载影响，不把其差值归因于shader优化；shader公式没变。新版IMU年龄快照最大5.76 ms，短时统计不能保证无偶发抖动或长期热降频。屏幕仍60 Hz，120是提交率。

## 实现

- Windows保留Media Foundation RGB32的BGRA字节，用Vulkan image view映射色序，避免CPU逐像素转换。
- 相机帧在最后一个共享读者释放后回收到带互斥锁的池，最多保留3个空闲缓冲；不覆盖仍在使用的图像。
- Detail默认120 Hz有界提交，Windows优先使用高精度等待计时器，失败回退；跳过失效节拍，不积累待补交的旧帧。T循环60/120/180，U仍可切换无上限。
- 保留fence/acquire之后再读取最新IMU的顺序；原图窗口先非阻塞获取显示图像，再做整图上传。
- 新增真实queueSubmit调用前时间、相机发布延迟、提交间隔和节拍超时指标。它们均不能代表屏幕像素亮起时刻。

## 验证

- CTest 4项通过：数学/协议、两种运动模式回归、IMU时钟、渲染节拍。
- GPU对照15项通过，包括BGRA全图、带stride的ROI、格式切换、异步上传生命周期和原图；最大RGB误差1/255。当前机器validation layer不可用，不能宣称完成Vulkan验证层检查。
- 时间标定14项Python测试通过，包含非零k1–k4、超过90°射线和折返模型拒绝。
- 鱼眼工具已知内参合成求解、棋盘检测、失败保留配置测试通过；尚未做用户真实镜头棋盘标定。
- 棋盘SVG生成命令及PowerShell脚本语法验证通过。

原始记录位于`artifacts/latency-opt/`：`comparison.json`、`baseline60-fresh.csv`、`after120.csv`和`gpu/reference_report.json`。

## 重新标定时间

采集链路改变后，旧208 ms不能假定继续准确；本轮为了可比性没有覆盖用户的时间配置，也没有根据未经验证的驱动时间戳自动推测新值。先运行时间标定，再评价转头跟随：

```powershell
powershell -ExecutionPolicy Bypass -File scripts/calibrate_latency.ps1 -Profile Detail -Seconds 20 -Interactive
```

回车开始后静置2秒，再将相机和IMU整体左右/上下转动5–8次，中间不规则停顿。鱼眼棋盘标定可后续做，命令及说明见[fisheye-calibration.md](fisheye-calibration.md)。

## 官方依据

- [Windows高精度等待计时器](https://learn.microsoft.com/en-us/windows/win32/api/synchapi/nf-synchapi-createwaitabletimerexw)
- [Vulkan MAILBOX呈现语义](https://docs.vulkan.org/refpages/latest/refpages/source/VkPresentModeKHR.html)
