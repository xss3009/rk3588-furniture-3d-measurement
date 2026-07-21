# 项目接力总览

本文档面向在另一台电脑继续开发、构建、部署和实机调试的接手人员。稳定基线为四角度采集主线 `main`；十二角实验保留在 `feature/npu-12-angle-experiment`，不得直接合并到现场版本。

## 1. 获取仓库

```bash
git clone https://github.com/xss3009/rk3588-furniture-3d-measurement.git
cd rk3588-furniture-3d-measurement
git switch main
git tag --points-at HEAD
```

先阅读：

- [新电脑搭建](docs/NEW_COMPUTER_SETUP.md)
- [板端运行清单](deployment/BOARD_RUNTIME_MANIFEST.md)
- [AMP 构建与烧录](build_flash_notes/BUILD_FLASH.md)
- [摄像头更换与重标定](docs/CAMERA_REPLACEMENT_AND_RECALIBRATION.md)
- [v1.0.1 发布说明](RELEASE_NOTES_v1.0.1.md)

## 2. 代码边界

| 目录 | 内容 |
| --- | --- |
| `firmware_rtthread_amp/` | 便于阅读和测试的 RT-Thread AMP 工程快照 |
| `sdk_overlay/` | 覆盖到野火/鲁班猫 Generic SDK 根目录的可构建文件 |
| `linux_dashboard/` | 网页上位机后端、前端及 systemd 服务 |
| `linux_vision_capture/` | RGB-D、四角采集、点云融合、测量、相机恢复和 NPU 接口 |
| `tools/`、`tests/` | 主机侧校验、部署辅助和实机验收脚本 |
| `docs/`、`build_flash_notes/` | 答辩、联网、构建、烧录和现场调试说明 |

完整 RK3588 SDK、rootfs、交叉工具链、OpenNI2/RKNN 第三方二进制、采集会话、PLY、日志和镜像不进入 Git。它们体积大、受上游许可或板卡环境约束，应按文档重新获取或生成。

## 3. 当前硬件约定

- 转盘直径：`250 mm`
- 转盘闭环步进电机：CAN ID `1`
- 高度线轨闭环步进电机：CAN ID `2`，机械范围 `0-399 mm`
- 云台 Pan：串口舵机 ID `1`
- 云台 Tilt：串口舵机 ID `2`
- 当前四角采集：`0/90/180/270 deg`
- 当前标定位姿：高度约 `390 mm`、Pan `-0.5 deg`、Tilt `62 deg`
- 当前相机配置：ASUS Xtion，USB `1d27:0601`；实际拓扑和 OpenNI 驱动必须在目标板重新核验

## 4. 当前运行数据布局

板端会话应存放在独立数据分区：

```text
/userdata/xtion_demo/sessions
```

兼容路径：

```text
/home/cat/xtion_demo/sessions -> /userdata/xtion_demo/sessions
```

`rtpa-dashboard.service` 使用 `RequiresMountsFor=/userdata`，避免数据分区未挂载时把采集结果写回容量较小的根分区。

## 5. 版本和验证边界

`v1.0.0` 是此前公开基准。`v1.0.1` 汇总其后的四角稳定线修复、网页结果状态、点云几何、相机恢复/USB 音频隔离、服务配置和接力文档。

本次提交前会运行主机静态测试、Dashboard/视觉单元测试、语法检查和仓库完整性检查。主机测试通过不等于实机运动通过。涉及机械运动、相机 USB 复位、AMP 烧录的结论必须以对应板端验收记录为准。

## 6. 接手后的第一轮操作

1. 核对 `git status` 为空且处于 `main` 的发布标签。
2. 按新电脑文档准备完整 SDK 和 Python/Linux 依赖。
3. 运行仓库测试，不要先连接运动硬件。
4. 对照板端清单核对分区、服务、ABI、相机和标定文件。
5. 首次运动前清场，确认硬件急停可用，从低速、小行程、单轴开始。
6. 更换相机或移动转盘后，先重做内参/外参、转轴、空转盘平面和圆柱 ROI 标定，再允许发布尺寸和翘曲度。
