# 构建、运行与烧录说明

## 1. RT-Thread AMP 固件

阅读入口位于 `firmware_rtthread_amp/`，可复现构建入口位于 `sdk_overlay/rtos/bsp/rockchip/rk3588-64/`。核心应用代码在 `applications/`。

关键文件：

- `rtpa_app.c`：RT-Thread 实时任务、状态发布和联动调度入口。
- `rtpa_stepper.c`：CAN 闭环步进电机、线轨和转盘控制。
- `rtpa_gimbal.c`：二轴串口总线云台控制和低位防撞约束。
- `rtpa_abi.h`：Linux 与 RT-Thread 共享内存 ABI。
- `rtpa_shm.c`：共享内存读写与状态同步。

### 1.1 使用 overlay 复现构建

1. 准备与作品开发环境一致的 RK3588 Generic SDK。
2. 将本仓库 `sdk_overlay/` 目录中的内容覆盖到 SDK 根目录。
3. 进入 SDK 的 `rtos/bsp/rockchip/rk3588-64`。
4. 使用原 SDK 的 SCons/交叉编译环境执行构建脚本。
5. 构建完成后生成 FIT 格式 `amp.img`。
6. 现场烧录时只烧录 FIT `amp.img` 到 AMP 分区，不直接烧裸 `rtt3.bin`。

本仓库不包含完整 SDK、rootfs、交叉工具链和已编译镜像，因此不能脱离完整 SDK 单独编译。

## 2. Linux 网页控制中心

源码入口位于 `linux_dashboard/`。

主要入口：

- `dashboard_server.py`：HTTP 服务、控制接口、结果管理和共享内存命令入口。
- `static/index.html`：网页控制中心主界面。
- `static/app.js`：运动控制、结果时间线、MSH 控制台、PLY 查看等前端逻辑。
- `static/style.css`：页面布局和终端样式。

运行前需要确保板端 Python 环境具备项目所需依赖，并确认 RT-Thread AMP 固件已运行、共享内存 ABI 可访问。网页控制中心依赖本机 HTTP 服务、静态前端资源、共享内存控制接口和 8080 图像流服务。

## 3. Linux RGB-D 采集与点云处理

源码入口位于 `linux_vision_capture/`。

主要入口：

- `capture_session.py`：四角度/多位置采集、RGB/Depth/PLY/session 元数据保存。
- `turntable_scan.py`：点云反变换、滤波、融合、AABB 尺寸计算。
- `xtion_mjpeg_server.py`：ASUS Xtion Pro Live 图像流服务。
- `cpp/xtion_rga_mpp_mjpeg.cpp`：OpenNI + RGA/MPP 图像流链路。

运行前需要连接 ASUS Xtion Pro Live，并确认 OpenNI2、Open3D、相机权限和 USB 枚举正常。RGA/RKNN 相关能力依赖板端系统镜像和对应运行库；若仅在普通 PC 上阅读或测试 Python 逻辑，可先运行不依赖硬件的单元测试。

## 4. 现场验证建议

- 上电后先执行全轴回零，确认高度轴、转盘和云台状态正常。
- 在高度轴低于 20 mm 时测试 Tilt/Pan 防撞约束。
- 执行一次四角度采集，确认生成 RGB、Depth、PLY 和 `session.json`。
- 在网页结果页面查看长宽高、翘曲度和 PLY 三维模型。
- 若相机无画面，先检查 USB 枚举、OpenNI 占用进程和 8080 图像流服务状态。
