# 家具关键尺寸检测与三维数据采集系统

本仓库为 2026 嵌入式大赛应用赛道作品的 GitHub 上传代码包。项目面向家具关键尺寸检测与三维数据采集场景，基于 RK3588 AMP 异构多核架构构建 Linux + RT-Thread 协同系统。

本仓库不是完整 RK3588 SDK，而是一个“核心源码 + SDK overlay”的可复现构建包。评审或开发者准备同版本完整 SDK 后，可将 `sdk_overlay/` 覆盖到 SDK 根目录，再按 `build_flash_notes/BUILD_FLASH.md` 中的步骤复现 RT-Thread AMP 固件构建。

RT-Thread 运行在独立实时核上，负责 CAN 闭环步进电机、线轨、转盘、二轴串口总线云台、上电回零、故障恢复、联动调度和低位防撞约束。Linux 端负责网页控制中心、ASUS Xtion Pro Live RGB-D 相机采集、Open3D 点云处理、RKNN 前景识别/分割、RGA 图像预处理、尺寸测量和结果展示。

## 开源范围与官方 SDK 复现

本仓库开源本作品自有源码、配置、测试、文档和可复现 SDK overlay，不重新分发完整野火/鲁班猫 RK3588 Generic SDK、rootfs、交叉工具链、固件镜像或构建产物。

本作品源码仓库不建议、也不需要重新打包上传完整野火/鲁班猫 RK3588 Generic SDK。比赛要求的是作品源码开源；本仓库已经包含本作品相关的 RT-Thread AMP 固件源码、Linux 侧控制/采集/点云处理源码、构建配置、测试、文档和 `sdk_overlay/` 原路径覆盖包。完整 SDK、rootfs、交叉工具链、预编译二进制和固件镜像属于第三方依赖，应由评审按上游官方仓库获取。

### 上游 SDK 来源

- 官方 manifests 仓库：<https://github.com/LubanCat/manifests>
- 野火 LubanCat_Gen_SDK 文档：<https://doc.embedfire.com/linux/rk356x/build_and_deploy/zh/latest/building_image/lubancat_sdk/lubancat_gen_sdk.html>
- SDK 项目 remote：`https://github.com/LubanCat/`
- 本作品开发基线 manifest：`lubancat_linux_generic.xml`
- 本机 SDK 当前解析目标：`lubancat_linux/lubancat_linux_generic_20260114.xml`

### 获取官方 SDK

在 Linux/WSL 环境中准备 SDK 根目录：

```bash
mkdir -p ~/LubanCat_SDK/Generic_SDK
cd ~/LubanCat_SDK/Generic_SDK
repo init -u https://github.com/LubanCat/manifests.git -b linux -m lubancat_linux_generic.xml
.repo/repo/repo sync -c -j4
```

如果 `repo init` 拉取 `git-repo` 失败，可按野火文档追加清华镜像 repo 地址：

```bash
repo init \
  -u https://github.com/LubanCat/manifests.git \
  -b linux \
  -m lubancat_linux_generic.xml \
  --repo-url https://mirrors.tuna.tsinghua.edu.cn/git/git-repo
```

### 应用本作品源码 overlay

克隆本仓库后，将 `sdk_overlay/` 内容覆盖到官方 SDK 根目录：

```bash
git clone https://github.com/xss3009/rk3588-furniture-3d-measurement.git rtpa_source
cd ~/LubanCat_SDK/Generic_SDK
cp -a /path/to/rtpa_source/sdk_overlay/. .
```

覆盖完成后，本作品 RT-Thread AMP BSP 位于：

```text
rtos/bsp/rockchip/rk3588-64
```

### 构建和烧录入口

构建、烧录和现场验证步骤见：

```text
build_flash_notes/BUILD_FLASH.md
```

核心路径：

```bash
cd ~/LubanCat_SDK/Generic_SDK/rtos/bsp/rockchip/rk3588-64
./build.sh
```

生成 FIT 格式 `amp.img` 后，只烧录 `amp.img` 到 AMP 分区，不直接烧裸 `rtt3.bin`。

### 为什么不上传完整 SDK

- 完整 SDK 体积大，包含 rootfs、工具链、镜像、二进制和大量与作品无关的第三方代码。
- 第三方 SDK 的再分发和重新授权边界不应由本作品仓库承担。
- 本仓库用 `sdk_overlay/` 保留本作品修改后的原路径源码，评审可以在官方 SDK 上覆盖复现，既满足作品源码公开，也保留可构建性。
- `firmware_rtthread_amp/` 是便于评审阅读的精简视图，`sdk_overlay/` 是用于复现构建的原路径视图；最终构建以 `sdk_overlay/` 为准。

## 目录结构

| 目录 | 内容 |
| --- | --- |
| `firmware_rtthread_amp/` | RT-Thread AMP 实时核相关源码、板级配置、调试工具、静态测试和接口文档 |
| `linux_dashboard/` | 网页控制中心，包含控制页面、事件记录、MSH 控制台、结果时间线和 PLY 查看相关前端/后端代码 |
| `linux_vision_capture/` | RGB-D 相机采集、四角度/多位置采集、点云生成、点云融合和尺寸计算代码 |
| `docs_assets_min/` | README 和报告中使用的核心系统图、实物图、流程图和代码证据图 |
| `build_flash_notes/` | 构建、运行、AMP 烧录和现场验证说明 |
| `sdk_overlay/` | 可覆盖回完整 SDK 的源码、配置、脚本和 BSP 构建文件 |

## 已实现能力

- RK3588 AMP 架构下 Linux 与 RT-Thread 分工协同。
- RT-Thread 侧执行 CAN 闭环步进电机、线轨、转盘和串口总线云台控制。
- 共享内存 ABI 同步转盘角度、线轨高度、Pan/Tilt 姿态、状态字、错误码和采集令牌。
- 网页控制中心集成实时画面、运动控制、事件记录、MSH 控制台、结果时间线和 PLY 模型查看。
- Linux 侧完成 RGB/Depth/Depth Raw/PLY/session 元数据保存。
- Open3D 完成点云滤波、多角度合并、AABB 长宽高计算和翘曲度结果展示。
- RKNN 前景识别/分割和 RGA 图像预处理纳入系统图像处理链路。
- 低位防撞约束：高度轴低于 20 mm 时禁止 Tilt 小于 0°；Tilt 接近 0° 时限制 Pan 在 ±30° 内。

## 规划能力

- 在现有联动控制、分层采集和四角度采集基础上，继续扩展旋转螺旋持续扫描，提高点云覆盖密度和模型完整度。

## 快速入口

1. RT-Thread AMP 固件源码：查看 `firmware_rtthread_amp/applications/rtpa_app.c`、`rtpa_stepper.c`、`rtpa_gimbal.c`、`rtpa_abi.h`。
2. 网页控制中心：查看 `linux_dashboard/dashboard_server.py` 与 `linux_dashboard/static/`。
3. 视觉采集与点云处理：查看 `linux_vision_capture/capture_session.py` 与 `linux_vision_capture/turntable_scan.py`。
4. 构建和烧录说明：查看 `build_flash_notes/BUILD_FLASH.md`。
5. SDK 复现覆盖包：查看 `sdk_overlay/rtos/bsp/rockchip/rk3588-64/`。

## 复现构建方式

1. 按上文“获取官方 SDK”准备野火/鲁班猫 RK3588 Generic SDK。
2. 将本仓库 `sdk_overlay/` 下的内容覆盖到 SDK 根目录。
3. 进入 SDK 中的 `rtos/bsp/rockchip/rk3588-64`。
4. 使用原 SDK 的 RT-Thread/SCons/交叉编译环境构建。
5. 生成 FIT 格式 `amp.img` 后，只烧录 `amp.img` 到 AMP 分区，不直接烧裸 `rtt3.bin`。

## 上传包说明

本目录是从完整 RK3588 SDK 中抽取出的可复现 overlay 包，只保留作品核心实现、构建配置和必要说明。完整 SDK、rootfs、编译输出、固件镜像、日志、缓存、采集 session、大体积 RGB/Depth/PLY 原始数据均未纳入本仓库。
