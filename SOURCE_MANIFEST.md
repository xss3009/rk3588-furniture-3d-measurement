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

## 模块范围

- RT-Thread：多轴驱动、联动状态机、低位防撞、安全状态与采集令牌接口。
- Linux dashboard：设备状态、运动控制、MSH 交互、采集任务、结果时间线和 PLY 查看接口。
- 视觉采集：RGB-D/PLY/session 元数据、OpenNI2/RGA/Open3D 入口、点云配准与测量流程。
- NPU：数据集整理、Fast-SCNN 训练、ONNX 导出、RKNN Toolkit2 转换和质量门禁脚本。
- 构建与部署：SDK overlay、FIT `amp.img` 打包说明以及 AMP 分区烧录约束。

仓库中的配置值是复现起点，不替代目标设备上的标定和验收。转盘直径、相机姿态、机械边界、急停输入和各轴方向必须在实际装配后重新核对。固件部署范围始终仅限 FIT `amp.img` 对应的 AMP 分区。
