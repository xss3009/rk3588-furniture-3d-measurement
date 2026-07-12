# 家具关键尺寸检测与三维数据采集系统

本仓库是 2026 嵌入式大赛应用赛道作品的 GitHub 上传代码包，面向家具关键尺寸检测与三维数据采集场景。系统基于 RK3588 AMP 异构多核架构，采用 Linux + RT-Thread 协同方式：RT-Thread 运行在实时核，负责高度轴、转盘、二轴云台、回零、安全约束和联动调度；Linux 负责网页控制中心、RGB-D 相机采集、点云处理、结果管理和 PLY 模型展示。

本仓库不是完整 RK3588 SDK。仓库只保留作品关键源码、配置、脚本、测试、最小文档和 `sdk_overlay/`，用于在完整 SDK 上复现构建。

## 2026-07-12 已验证基线

- 验证板卡：`192.168.3.156`。
- 已验证 AMP `amp.img` SHA256：`d069487251e4b31e38d76fb0e6c63f631316b9dd318e7f2f335208c0f5d5b6f7`。
- 相机稳定模式：RGB `640x480@15`，Depth `640x480@30`；链路支持 xHCI 自动恢复，单次采集在独立子进程中执行，避免采集故障拖垮主服务。
- `linux_vision_capture/turntable_roi.json` 使用 `250 mm` 转盘直径，标定姿态为高度 `375 mm`、Pan `0`、Tilt `70`。
- 2026-07-12 连续三轮四角度采集通过；随后从高度 `325 mm`、Tilt `50.7` 的任意起始姿态自动预置到标定姿态，第四轮四角度采集通过，采集握手计数 `ready/done=4/4`。
- 高度轴 `0-399 mm` 全量程验证通过。上述现场结果未改动比赛报告。

这些结果证明当前配置下的功能验收，不等同于“完全安全”。高 Tilt 区域的真实碰撞边界仍需现场人工限制和观察；GPIO 急停信号在软件侧对高度轴、转盘和 Pan/Tilt 的全轴覆盖尚未得到完整证明。

## 目录结构

| 目录 | 内容 |
| --- | --- |
| `firmware_rtthread_amp/` | RT-Thread AMP 关键源码、板级配置、调试工具、静态测试和接口文档 |
| `linux_dashboard/` | 网页控制中心后端、前端页面、MSH 控制台、结果时间线和 PLY 查看接口 |
| `linux_vision_capture/` | RGB-D 采集、四角度采集、点云生成、点云融合和测量相关代码 |
| `sdk_overlay/` | 可覆盖回完整 SDK 的原路径 overlay，用于复现 AMP 构建 |
| `build_flash_notes/` | 构建、运行、烧录和现场验证说明 |
| `docs_assets_min/` | README/报告引用的少量核心图片素材 |

## 已实现能力

- RK3588 AMP：Linux 与 RT-Thread 协同运行。
- RT-Thread：CAN 闭环步进电机、线轨高度轴、转盘、串口总线二轴云台、回零、故障恢复和联动约束监督。
- 共享内存 ABI：同步高度、转盘角度、Pan/Tilt、状态字、错误码、采集令牌和 MSH 输出。
- 网页控制中心：运动控制、事件记录、MSH 控制台、相机流、结果时间线和 PLY 点云查看。
- RGB-D 采集：保存 RGB、Depth、Depth Raw、PLY 和 `session.json` 元数据。
- 点云处理：Open3D/NumPy 点云滤波、拼接、AABB 尺寸测量和翘曲度结果展示。
- 图像链路：RGA 预处理、RKNN 前景识别/分割接口集成。
- 软件联动约束：高度 0-20 mm 时 Tilt 不允许低于约束范围；Tilt 接近 0° 时 Pan 限制在 ±30°。该约束不能替代机械限位、人工观察或经证明覆盖全轴的硬件急停。

## 规划能力

- 在现有四角度/多位置采集基础上扩展旋转螺旋持续扫描，提高点云覆盖密度和模型完整度。

## 快速入口

- RT 固件核心：`firmware_rtthread_amp/applications/rtpa_app.c`、`rtpa_stepper.c`、`rtpa_gimbal.c`、`rtpa_abi.h`
- 网页控制中心：`linux_dashboard/dashboard_server.py`、`linux_dashboard/static/`
- 视觉采集：`linux_vision_capture/capture_session.py`、`xtion_pointcloud_capture.py`、`cpp/xtion_rga_mpp_mjpeg.cpp`
- 构建烧录：`build_flash_notes/BUILD_FLASH.md`
- SDK 复现 overlay：`sdk_overlay/rtos/bsp/rockchip/rk3588-64/`

## 复现方式

1. 准备同版本完整 RK3588 Generic SDK。
2. 将本仓库 `sdk_overlay/` 覆盖到 SDK 根目录。
3. 进入 `rtos/bsp/rockchip/rk3588-64`。
4. 执行 `./build.sh 3 && ./mkimage.sh`。
5. 只烧录 FIT 格式 `amp.img` 到 AMP 分区，不覆盖 Linux/rootfs/boot。
