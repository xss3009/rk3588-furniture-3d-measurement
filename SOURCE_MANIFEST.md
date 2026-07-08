# 源码抽取清单

本仓库是比赛上传用可复现 overlay 代码仓，不是完整 RK3588 SDK。仓库同时保留便于阅读的分组目录，以及可覆盖回完整 SDK 的 `sdk_overlay/` 相对路径目录。

完整 SDK 按野火/鲁班猫官方 `LubanCat/manifests` 仓库获取，本作品开发基线使用 `lubancat_linux_generic.xml`，本机 SDK 当前解析到 `lubancat_linux/lubancat_linux_generic_20260114.xml`。具体复现步骤见 `REPRODUCE_WITH_OFFICIAL_SDK.md`。

## 已抽取内容

| 目标目录 | 来源 | 说明 |
| --- | --- | --- |
| `firmware_rtthread_amp/applications` | `rtos/bsp/rockchip/rk3588-64/applications` | RT-Thread AMP 应用层源码，包含运动控制、云台控制、共享内存 ABI、MSH 和系统状态 |
| `firmware_rtthread_amp/board` | `rtos/bsp/rockchip/rk3588-64/board` | RK3588 板级配置、IOMUX 和 defconfig |
| `firmware_rtthread_amp/tools` | `rtos/bsp/rockchip/rk3588-64/tools` | Linux 侧调试脚本、daemon 源码、systemd 服务文件和 CAN 诊断工具源码 |
| `firmware_rtthread_amp/docs` | `rtos/bsp/rockchip/rk3588-64/docs` | CAN 电机接口、Linux 共享内存接口、电路板设计和调试说明 |
| `firmware_rtthread_amp/tests` | `rtos/bsp/rockchip/rk3588-64/tests` | 与本作品相关的静态测试脚本 |
| `linux_dashboard` | `rtos/linux_vision/dashboard` | 网页控制中心后端、前端页面、样式和测试 |
| `linux_vision_capture` | `rtos/linux_vision` | RGB-D 相机采集、点云生成、四角度/多位置采集、C++ 图像流和测试 |
| `docs_assets_min` | `H:/BiSai/26QianSai/04_docs_assets/figures` | 报告和 README 需要引用的核心图件 |
| `sdk_overlay/rtos/bsp/rockchip/rk3588-64` | `rtos/bsp/rockchip/rk3588-64` | 可覆盖回完整 SDK 的 RT-Thread AMP BSP、构建配置、源码、脚本、文档和测试 |

## 明确未纳入内容

- 完整 `Generic_SDK`
- rootfs、Ubuntu/Debian binary 目录和完整系统镜像
- `exports/`、`Image/`、`*.img`、`*.bin` 等构建/烧录产物
- `tmp/`、日志、缓存、`__pycache__`
- 旧版报告渲染目录、页面 PNG、PDF 中间件
- 采集 session、大体积 RGB/Depth/PLY 原始数据
- 与本作品无关的 BSP 示例、第三方示例和历史调试快照

## 使用方式

若需要重新构建 RT-Thread AMP 固件，请准备同版本完整 SDK，将 `sdk_overlay/` 内容覆盖到 SDK 根目录，然后进入 `rtos/bsp/rockchip/rk3588-64` 使用原 SDK 工具链构建 FIT 格式 `amp.img`。本仓库不能单独替代完整 SDK，但能保存本作品相关源码、构建配置和复现说明。

`firmware_rtthread_amp/` 是便于评审阅读的精简分组视图；`sdk_overlay/` 是用于复现构建的原路径视图。两者内容有重叠，最终构建复现以 `sdk_overlay/` 为准。
