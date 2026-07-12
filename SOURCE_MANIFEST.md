# Source Manifest

本清单说明 `06_github_upload_repo` 中各目录来源和上传边界。

`sdk_overlay/` 只是作品相关文件的原路径覆盖包，不是完整 RK3588 SDK，也不能脱离同版本完整 SDK、rootfs 和工具链独立替代上游 SDK。

## 来源

- `firmware_rtthread_amp/`：来自 `Generic_SDK/rtos/bsp/rockchip/rk3588-64` 的 BSP 关键源码、配置、工具、测试和文档。
- `sdk_overlay/rtos/bsp/rockchip/rk3588-64/`：保持 SDK 原始相对路径的 overlay，可直接覆盖到完整 SDK 根目录。
- `sdk_overlay/rtos/bsp/rockchip/common/`：CANFD 驱动、RK3588 HAL/CMSIS 中与本作品 AMP/CAN 链路相关的公共层改动。
- `sdk_overlay/device/rockchip/`：单一 `amp3` 载荷的 FIT 描述和 AMP 打包脚本。
- `sdk_overlay/kernel-6.1/arch/arm64/boot/dts/rockchip/`：Linux 侧 AMP、共享内存和 RPMsg 内存保留配置。
- `linux_dashboard/`：来自 `Generic_SDK/rtos/linux_vision/dashboard`，包含当前最新 `dashboard_server.py` 和前端静态资源。
- `linux_vision_capture/`：来自 `Generic_SDK/rtos/linux_vision` 的采集、点云和视觉处理代码，不包含采集结果数据。
- `docs_assets_min/`：报告和 README 需要引用的少量核心图件。

## 不包含

- 完整 RK3588 SDK、rootfs、交叉工具链。
- `build/`、`Image/`、`exports/`、`.sconsign.dblite`。
- `*.img`、`*.bin`、`*.elf`、`*.map`、`*.so`、`*.a`。
- 采集 session、RGB/Depth 原始大数据、`*.ply`、日志和缓存。
- 报告渲染中间目录、PDF、临时文件。

## 当前关键更新

- RT-Thread 联动控制、低位防撞、安全状态、云台 busy guard 和空闲保持修正。
- Linux dashboard 运动中重复点击跳过、结果时间线、PLY 读取接口和导入结果展示支持。
- 视觉采集链路保留 RGB-D/PLY/session 元数据、OpenNI2/RGA/Open3D 入口，并包含 xHCI 自动恢复和采集子进程隔离。
- 现场板卡为 `192.168.3.156`；已验证 `amp.img` SHA256 为 `d069487251e4b31e38d76fb0e6c63f631316b9dd318e7f2f335208c0f5d5b6f7`，烧录范围仍仅限 AMP 分区中的 FIT `amp.img`。
- 稳定相机模式为 RGB `640x480@15` + Depth `640x480@30`；`turntable_roi.json` 的转盘直径为 `250 mm`，标定姿态为高度 `375 mm`、Pan `0`、Tilt `70`。
- 2026-07-12 三轮四角度采集通过；从高度 `325 mm`、Tilt `50.7` 的任意姿态自动预置后，第四轮也通过，采集握手 `ready/done=4/4`；高度 `0-399 mm` 全量程通过。
- 上述验收不证明完全安全：高 Tilt 碰撞边界仍需人工限制，GPIO 急停软件全轴覆盖尚未证明。本轮事实校正未修改比赛报告。
