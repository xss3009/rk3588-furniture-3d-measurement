# v1.0.1 四角稳定基线

## 范围

本版本基于 `v1.0.0`，汇总现场调试后的四角采集主线，不包含 `feature/npu-12-angle-experiment`。

## 主要变化

- RT-Thread：更新 MKS CAN 严格 ACK/恢复、转盘相对调度、四角联动和对应静态测试。
- Dashboard：完善故障清除、相机重连、启动等待、采集互斥和结果处理中状态。
- 视觉：改进相机进程与受限 USB 恢复、Xtion 音频接口隔离、点云立正/ROI/几何质量处理。
- 部署：Dashboard 增加 `/userdata` 挂载依赖，采集会话迁移到独立数据分区。
- 文档：加入新电脑接力、板端运行清单、摄像头更换重标定、局域网访问及现场答辩资料。

## 数据与兼容性

- 四角采集角度保持 `0/90/180/270 deg`。
- 标准坐标保持长度=X、宽度=Z、高度=Y。
- 历史会话没有会话级标定或质量证据时保持 unavailable，不使用 0 或当前标定伪造结果。
- 当前 `turntable_roi.json` 对应直径 250 mm、约 390 mm/-0.5 deg/62 deg 的安装位姿。

## 验证边界

发布前隔离工作树验证结果：

- Dashboard：335 项通过。
- 视觉/NPU：320 项通过，21 项 POSIX USB 假 sysfs 测试在 Windows 环境跳过。
- 结果链路端到端：2 项通过。
- 仓库级工具：117 项通过。
- Playwright 页面布局：24 项通过。
- RT-Thread 静态契约：89 个脚本通过；依赖完整 SDK 的集成项按设计跳过。
- Shell、Python、JavaScript 语法和 3 份 DOCX 结构检查通过。

2026-07-21 打包时板端 SSH 不可达，因此没有重新确认板端运行文件 SHA、AMP 分区 SHA 或实时运动状态。恢复连接后必须按 `deployment/BOARD_RUNTIME_MANIFEST.md` 补做只读核对和实机验收。

## 升级与回退

- 升级 Linux 文件前先按 SHA256 备份，逐文件部署并重启对应服务。
- AMP 只烧录 FIT `amp.img` 到 AMP 分区，并保留完整 4 MiB 分区备份。
- 回退到 `v1.0.0` 时必须同时回退匹配的 AMP、Dashboard、视觉文件和标定配置，不能只回退其中一层。
