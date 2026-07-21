# RGB-D 摄像头更换与重新标定

摄像头型号、安装位姿、转盘位置或支架发生变化后，旧标定不能继续用于尺寸测量。必须重新建立设备识别、深度尺度、相机内参、转盘坐标系和质量基线。

## 1. 先记录新设备

```bash
lsusb
lsusb -t
udevadm info --query=property --path=/sys/bus/usb/devices/<USB拓扑>
python3 linux_vision_capture/tools/xtion_device_diag.py
```

记录：

- 厂商/产品、USB VID:PID、序列号
- `/sys/bus/usb/devices/` 拓扑和所属控制器
- RGB/Depth 支持的分辨率、帧率、像素格式
- OpenNI2 驱动库、设备插件和动态库搜索路径
- 相机是否暴露无关音频接口

当前恢复脚本只允许 ASUS Xtion `1d27:0601` 和固定 `3-1` 拓扑。更换设备时不能只改 VID/PID 常量；必须重新审核 USB 端口占用检查、控制器路径、恢复权限和测试，避免错误复位其他 USB 设备。

## 2. 新增相机适配层

保持上层采集输出契约不变：同步 RGB、深度预览、原始深度、PLY、时间戳和运动快照。相机后端应独立实现：

- 设备枚举与唯一选择
- RGB/Depth 同步和超时
- 深度单位到毫米的明确转换
- 无效深度、饱和、飞点和时间戳质量统计
- 断线后的进程重启与受限设备级恢复

禁止在不验证深度尺度的情况下复用 Xtion 参数。先用已知距离平面检查 500/1000/1500 mm 附近的尺度和偏差。

## 3. 标定顺序

1. 固定机械结构，完成线轨和云台零点确认。
2. 标定 RGB/Depth 内参及两者外参，保存分辨率、畸变参数和版本。
3. 清空转盘，只保留直径 `250 mm` 的黑色盘面。
4. 在目标采集位姿采集空转盘多帧，拟合盘面和三维转轴。
5. 生成新的 `turntable_roi.json`：`axis.point_mm`、`axis.direction`、`axis.angle_sign`、位姿、半径和高度范围。
6. 分别采集 0/90/180/270 deg，核对每帧绑定的高度、Pan、Tilt、转盘实际角度和 stationary 状态。
7. 用不对称标定物确认旋转正负号；轴向量翻转时必须同步验证逆旋转方向。
8. 重新计算转盘坐标到立正坐标的变换，确认长度=X、宽度=Z、高度=Y。
9. 空转盘验证背景/底板能被去除，再用已知尺寸的长方体和带细腿物体验证前景保留。

标定入口：

```bash
python3 linux_vision_capture/turntable_calibration.py --help
python3 linux_vision_capture/turntable_scan.py --help
```

当前标定快照为 `linux_vision_capture/turntable_roi.json`。部署时应把该文件随会话复制并记录 SHA256；历史会话缺少自己的标定快照时，不允许套用当前标定生成伪测量。

## 4. 质量门

- 四帧必须来自同一会话，角度和运动快照完整。
- 高度/Pan/Tilt 必须在标定容差内且采集时静止。
- RGB/Depth 帧计数持续增长，不接受重启前缓存帧。
- 四帧配准连通，不能出现两层转盘或明显重影。
- 圆柱 ROI 只保留转盘垂直投影上方区域。
- 底板安全带、背景和统计离群点剔除后，细腿等真实结构仍保留。
- 数据不足或质量门失败时尺寸/翘曲度必须为 unavailable/null，不能用 0 冒充。

## 5. 回归测试

```bash
python3 -m unittest discover -s linux_vision_capture/tests -p 'test_*.py'
```

实机至少完成：空转盘、已知尺寸块、细腿物体各三轮四角采集。记录原始帧、运动快照、标定 SHA、合并 PLY、measurement.json 和误差。只有这些证据通过，才可把新相机标为兼容。
