# 短曝光试验（2026-10-07）

后续已加入实时快捷键：↑/↓ 改画面亮度倍率；←/→ 改相机时差，每次 5 ms；Shift+←/→ 改预测提前量，每次 5 ms；−/＋ 改硬件增益。当前值和按键提示在预览左上角。画面亮度与硬件增益是两项独立控制，均不改变手动曝光。

用户要求固定 5 ms，偏暗时提高手动增益。JR1300 的当前 Windows 控制接口以整数 log₂ 秒设置曝光；范围 −13…−1，步长 1。因此请求 5 ms 时选择最近的 −8，即标称 **3.90625 ms**，没有宣称已精确设置 5 ms。扩展曝光接口 GET 返回 0x80070057，未确认能经该接口设置精确 5 ms。

已将曝光设为手动，Get 读回 value=−8 / flags=2。原增益 7 下画面明显变暗，随后分别测试 11、15，最后保持 **15（上限）**，同样读回验证成功。这些数字是设备增益刻度，不能解释为倍数或 dB。测试场景下最大增益仍偏暗，需要补光才能评估转动时清晰度；没有擅自延长曝光。

| 设置 | 截图中央 80% 平均亮度（0–255） |
|---|---:|
| 原自动曝光 / 增益 7 | 113.96 |
| 手动 3.90625 ms / 增益 7 | 0.99 |
| 手动 3.90625 ms / 增益 11 | 3.04 |
| 手动 3.90625 ms / 增益 15 | 5.09 |

数字来自本次渲染截图，仅用于发现明显欠曝；相机和姿态可能移动，不是严格光度标定。控制读回也不是逐帧曝光元数据。截图会阻塞读回和文件写入，截图测试的提交频率不能作为实时性能验收。

证据在 `artifacts/exposure_before.png`、`exposure_short_gain7.png`、`exposure_short_gain11.png`、`exposure_short_gain15.png` 及 `exposure_final_controls.log`。

## 使用

```powershell
# 重新应用本次曝光和增益，再启动 Detail 预览
powershell -ExecutionPolicy Bypass -File scripts/run_short_exposure.ps1
# 只查看设备状态
build/camera_controls.exe
# 调参（设备支持的档位和实际读回会打印）
build/camera_controls.exe --exposure-ms 5 --gain 15
# 只验证参数，不写设备
build/camera_controls.exe --dry-run --exposure-ms 5 --gain 15
# 恢复自动曝光及试验前增益
build/camera_controls.exe --auto-exposure --gain 7
```

命令需要 `C:\msys64\mingw64\bin` 在 PATH 中；启动脚本已处理。`camera_controls` 已加入 Windows CMake 构建，不修改主程序滤波与重投影。

曝光变化可能改变有效图像时间。原自动曝光下的 217 ms 已保留为临时时差，将 `config/latency-detail.cfg` 的标定有效标记改为 0。旧文件备份到 `artifacts/latency-detail-before-short-exposure.cfg`。补光和曝光确定后，使用同一设置重新进行时间标定。

接口单位参考：[Microsoft CameraControlProperty](https://learn.microsoft.com/en-us/windows/win32/api/strmif/ne-strmif-cameracontrolproperty)。
