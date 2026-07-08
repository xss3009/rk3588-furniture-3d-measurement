# 使用官方 SDK 复现

## 结论

本作品源码仓库不建议、也不需要重新打包上传完整野火/鲁班猫 RK3588 Generic SDK。

比赛要求的是作品源码开源。本仓库已经包含本作品相关的 RT-Thread AMP 固件源码、Linux 侧控制/采集/点云处理源码、构建配置、测试、文档和 `sdk_overlay/` 原路径覆盖包。完整 SDK、rootfs、交叉工具链、预编译二进制和固件镜像属于第三方依赖，应由评审按上游官方仓库获取。

## 上游 SDK 来源

- 官方 manifests 仓库：<https://github.com/LubanCat/manifests>
- 野火 LubanCat_Gen_SDK 文档：<https://doc.embedfire.com/linux/rk356x/build_and_deploy/zh/latest/building_image/lubancat_sdk/lubancat_gen_sdk.html>
- SDK 项目 remote：`https://github.com/LubanCat/`
- 本作品开发基线 manifest：`lubancat_linux_generic.xml`
- 本机 SDK 当前解析目标：`lubancat_linux/lubancat_linux_generic_20260114.xml`

## 获取官方 SDK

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

## 应用本作品源码 overlay

克隆本仓库后，将 `sdk_overlay/` 内容覆盖到官方 SDK 根目录：

```bash
git clone https://github.com/xss3009/06_github_upload_repo.git rtpa_source
cd ~/LubanCat_SDK/Generic_SDK
cp -a /path/to/rtpa_source/sdk_overlay/. .
```

覆盖完成后，本作品 RT-Thread AMP BSP 位于：

```text
rtos/bsp/rockchip/rk3588-64
```

## 构建和烧录入口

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

## 为什么不上传完整 SDK

- 完整 SDK 体积大，包含 rootfs、工具链、镜像、二进制和大量与作品无关的第三方代码。
- 第三方 SDK 的再分发和重新授权边界不应由本作品仓库承担。
- 本仓库用 `sdk_overlay/` 保留本作品修改后的原路径源码，评审可以在官方 SDK 上覆盖复现，既满足作品源码公开，也保留可构建性。
- `firmware_rtthread_amp/` 是便于评审阅读的精简视图，`sdk_overlay/` 是用于复现构建的原路径视图；最终构建以 `sdk_overlay/` 为准。
