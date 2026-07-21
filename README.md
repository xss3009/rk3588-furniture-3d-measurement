# 家具关键尺寸检测与三维数据采集系统

本项目面向家具关键尺寸检测与三维数据采集场景，基于 RK3588 AMP 异构多核架构实现 Linux 与 RT-Thread 协同运行。RT-Thread 负责高度轴、转盘和二轴云台的实时控制、安全约束与自动采集编排；Linux 负责网页控制、RGB-D 采集、点云处理、尺寸测量和三维结果展示。

本仓库提供作品自有源码、配置、测试、文档及 `sdk_overlay/`，用于在野火/鲁班猫 RK3588 Generic SDK 上复现构建。仓库不包含完整 SDK、rootfs、交叉工具链或预编译固件镜像。

![系统架构](docs_assets_min/figures/system_architecture.png)

## 系统组成

| 模块 | 主要职责 |
| --- | --- |
| RT-Thread AMP 固件 | CAN 闭环步进电机、线轨高度轴、转盘、串口总线二轴云台、回零、故障恢复和联动监督 |
| 共享内存 ABI | 同步位姿、运动状态、错误码、采集令牌和 MSH 控制台输出 |
| Linux 网页控制中心 | 设备状态、运动控制、相机预览、事件记录、结果管理和 PLY 点云查看 |
| RGB-D 采集链路 | 同步采集 RGB、Depth、Depth Raw 和 PLY，记录采集位姿及会话元数据 |
| 点云与视觉处理 | Open3D/NumPy 滤波、四角度拼接、AABB 测量、RGA 预处理及 RKNN 前景识别/分割接口 |

## 仓库结构

```text
.
|-- firmware_rtthread_amp/   RT-Thread AMP 固件源码、配置、工具和测试
|-- linux_dashboard/         网页控制中心后端与前端
|-- linux_vision_capture/    RGB-D、点云、RGA/RKNN 相关代码
|-- sdk_overlay/             按完整 SDK 原路径组织的覆盖包
|-- build_flash_notes/       构建、烧录和运行说明
|-- docs_assets_min/         README 使用的核心图件
|-- tests/                   仓库级验收脚本
`-- tools/                   联动与采集测试工具
```

## 接力与复现

- [项目接力总览](HANDOFF.md)
- [新电脑开发环境搭建](docs/NEW_COMPUTER_SETUP.md)
- [板端运行清单](deployment/BOARD_RUNTIME_MANIFEST.md)
- [摄像头更换与重新标定](docs/CAMERA_REPLACEMENT_AND_RECALIBRATION.md)
- [v1.0.1 发布说明](RELEASE_NOTES_v1.0.1.md)

## 网页上位机源码

网页上位机完整源码位于 `linux_dashboard/`：

- `dashboard_server.py`：HTTP 服务、共享内存 ABI、运动控制、采集编排和结果接口。
- `static/index.html`：上位机主页面结构。
- `static/app.js`：设备状态、控制交互、MSH 控制台、采集进度和结果展示逻辑。
- `static/style.css`：桌面端与移动端页面样式。
- `tests/`：上位机接口和页面行为测试。

默认监听端口为 `8088`，启动方式见 [Linux Dashboard 说明](linux_dashboard/README.md)。

## 上游 SDK

完整 SDK 请从野火/鲁班猫官方渠道获取：

- 官方 manifests：<https://github.com/LubanCat/manifests>
- 野火 LubanCat_Gen_SDK 文档：<https://doc.embedfire.com/linux/rk356x/build_and_deploy/zh/latest/building_image/lubancat_sdk/lubancat_gen_sdk.html>
- LubanCat GitHub 组织：<https://github.com/LubanCat>

本项目使用 `lubancat_linux_generic.xml` manifest。准备 SDK：

```bash
mkdir -p ~/LubanCat_SDK/Generic_SDK
cd ~/LubanCat_SDK/Generic_SDK

repo init \
  -u https://github.com/LubanCat/manifests.git \
  -b linux \
  -m lubancat_linux_generic.xml

.repo/repo/repo sync -c -j4
```

若 `repo` 下载受限，可按野火文档配置镜像：

```bash
repo init \
  -u https://github.com/LubanCat/manifests.git \
  -b linux \
  -m lubancat_linux_generic.xml \
  --repo-url https://mirrors.tuna.tsinghua.edu.cn/git/git-repo
```

## 复现 AMP 固件

1. 获取本仓库并将 overlay 覆盖到完整 SDK 根目录。

   ```bash
   git clone https://github.com/xss3009/rk3588-furniture-3d-measurement.git rtpa_source
   cd ~/LubanCat_SDK/Generic_SDK
   cp -a /path/to/rtpa_source/sdk_overlay/. .
   ```

2. 构建 RT-Thread AMP 并生成 FIT 镜像。

   ```bash
   cd rtos/bsp/rockchip/rk3588-64
   ./build.sh 3
   ./mkimage.sh
   ```

3. 按 [BUILD_FLASH.md](build_flash_notes/BUILD_FLASH.md) 说明，仅将 FIT 格式 `amp.img` 烧录到 AMP 分区。不要将裸 `rtt3.bin` 写入分区，也不要覆盖 Linux 的 boot、rootfs 或其他分区。

## Linux 侧运行

Linux 侧需要 Python 3、OpenNI2、Open3D/NumPy、ASUS Xtion RGB-D 相机，以及对应平台的 RGA、RKNN 运行环境。主要入口：

- 网页控制中心：`linux_dashboard/dashboard_server.py`
- 四角度采集：`linux_vision_capture/capture_session.py`
- RGB-D/PLY 采集：`linux_vision_capture/xtion_pointcloud_capture.py`
- RGA 图像流：`linux_vision_capture/cpp/xtion_rga_mpp_mjpeg.cpp`
- RKNN 推理接口：`linux_vision_capture/rknn_runtime/`

详细依赖、启动方式和烧录步骤见 [构建与烧录说明](build_flash_notes/BUILD_FLASH.md)。

## 安全说明

软件约束用于降低联动过程中的碰撞风险，但不能替代机械限位、独立硬件急停和现场监护。首次部署或机械结构调整后，应在低速、小行程条件下重新确认各轴方向、零点、范围和云台碰撞边界。

## 许可与第三方组件

本仓库只发布本项目相关实现。完整 RK3588 SDK、RT-Thread、OpenNI2、Open3D、RKNN、RGA 等第三方组件分别遵循其上游许可。
