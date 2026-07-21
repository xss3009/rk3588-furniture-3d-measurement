# 新电脑开发环境搭建

## 1. 推荐环境

- Windows 10/11 + WSL2 Ubuntu，或原生 Ubuntu 20.04/22.04
- Git、Python 3.8+、PowerShell 7（运行 `.ps1` 静态测试时）
- 至少 100 GB 可用空间用于完整 RK3588 Generic SDK；SDK 不包含在本仓库
- 构建机使用野火/鲁班猫文档支持的 Ubuntu 与依赖版本

## 2. 克隆和分支

```bash
git clone https://github.com/xss3009/rk3588-furniture-3d-measurement.git
cd rk3588-furniture-3d-measurement
git switch main
git submodule status
```

当前仓库没有必须初始化的 Git submodule。`rknn-toolkit2` 通过工具脚本单独下载，不应作为嵌套仓库提交。

## 3. 获取完整 Generic SDK

参考：

- [LubanCat manifests](https://github.com/LubanCat/manifests)
- [野火 LubanCat Generic SDK 文档](https://doc.embedfire.com/linux/rk356x/build_and_deploy/zh/latest/building_image/lubancat_sdk/lubancat_gen_sdk.html)

```bash
mkdir -p ~/LubanCat_SDK/Generic_SDK
cd ~/LubanCat_SDK/Generic_SDK
repo init -u https://github.com/LubanCat/manifests.git -b linux -m lubancat_linux_generic.xml
.repo/repo/repo sync -c -j4
```

将本仓库 overlay 覆盖到 SDK 根目录：

```bash
cp -a /path/to/rk3588-furniture-3d-measurement/sdk_overlay/. ~/LubanCat_SDK/Generic_SDK/
```

构建和 AMP FIT 校验严格按 [BUILD_FLASH.md](../build_flash_notes/BUILD_FLASH.md) 执行。只允许把 `amp.img` 写入 AMP 分区，禁止写裸 `rtt3.bin`、Linux boot 或整盘镜像。

## 4. Python 与测试环境

Dashboard 单元测试依赖 Linux 的 `termios`，应在 WSL/Ubuntu 中运行：

```bash
cd /path/to/rk3588-furniture-3d-measurement
python3 -m unittest discover -s linux_dashboard/tests -p 'test_*.py'
python3 -m unittest discover -s linux_vision_capture/tests -p 'test_*.py'
python3 -m unittest discover -s tests -p 'test_*.py'
```

UI 布局测试需要 Playwright 和 Chromium：

```bash
python3 -m pip install playwright
python3 -m playwright install chromium
python3 -m unittest linux_dashboard.tests.test_dashboard_layout_playwright
```

点云实际处理需要 `numpy` 和 `open3d`；相机采集还需要目标板上的 OpenNI2/PrimeSense 驱动。纯单元测试通过替身隔离硬件依赖，不能证明目标相机可用。

RKNN Toolkit2 安装工具和锁定依赖位于：

```text
tools/rknn/install_rknn_toolkit2_2_3_2.py
tools/rknn/requirements-py38.lock
```

参考 [RKNN Toolkit2 工具文档](https://doc.embedfire.com/linux/rk356x/Ai/zh/latest/lubancat_ai/env/toolkit2.html)。主机训练/转换工具与板端 RKNN Runtime 版本必须匹配。

NPU 训练测试还需要 `linux_vision_capture/npu/requirements-host.txt` 中的
PyTorch/ONNX 依赖。Windows 下运行视觉测试时，POSIX 假 sysfs/符号链接测试会跳过；
这些 USB 恢复测试必须在 Linux 上补跑。结果链路端到端测试会导入 Dashboard，
建议统一在 WSL/Linux 中运行。

## 5. 部署 Linux 服务

板端默认目录：

```text
/home/cat/rtpa_dashboard
/home/cat/xtion_demo
/userdata/xtion_demo/sessions
```

部署前先备份板端文件并比较 SHA256。安装服务：

```bash
sudo install -m 0644 linux_dashboard/systemd/rtpa-dashboard.service \
  /etc/systemd/system/rtpa-dashboard.service
cd linux_vision_capture
sudo ./install_xtion_no_audio.sh
sudo systemctl daemon-reload
sudo systemctl enable --now rtpa-dashboard.service
```

验证：

```bash
findmnt /userdata
readlink -f /home/cat/xtion_demo/sessions
systemctl --no-pager -l status rtpa-dashboard rtpa-xtion-no-audio
curl -fsS http://127.0.0.1:8088/api/status
curl -fsS http://127.0.0.1:8080/status.json
```

局域网访问与换 WiFi/热点步骤见 `docs/网页上位机换网与远程连接教程.md`。不要把固定 IP 写进部署脚本，测试工具应通过 `--base-url` 指定当前地址。

## 6. 接力验收

```bash
python3 tools/sync_rt_overlay.py --check
git diff --check
git status --short
```

然后按 `deployment/BOARD_RUNTIME_MANIFEST.md` 核对板端版本。实机运动前必须确认急停、机械限位、CAN 终端电阻和运动空间；不要把主机侧测试结果当成硬件验收结果。
