# NPU 十二角采集实验设计

## 目标

在不修改网页 UI、Dashboard 控制接口、RT-Thread `scan4` 状态机和板端运行文件的前提下，新增一套主机侧十二角实验工具。工具用于比较四角与十二角点云覆盖、配准质量、尺寸误差和 NPU 前景分割效果；本阶段只编写和运行主机测试，不连接设备。

通过主机测试和后续实机验收后，该十二角版本计划发布为 `v1.1.0`。在验收完成前不得提前创建或移动 `v1.1.0` 标签。

## 隔离边界

- 基线固定为 Git 标签 `v1.0.0`，提交 `b720dc759d24725abb83f34eaefbfc09cdf37ae6`。
- 实验代码位于分支 `feature/npu-12-angle-experiment`。
- 目标发布版本为 `v1.1.0`；`v1.0.0` 保持不可变并继续作为现场基本功能回退点。
- 不修改 `linux_dashboard/`、`firmware_rtthread_amp/`、`sdk_overlay/` 和生产 `capture_session.py`。
- 不调用 `start_linkage_scan4`、`mark_linkage_capture_done` 或任何网页运动接口。
- 实验会话使用独立目录和 `experimental_multiview` 来源标记，始终设置 `formal_training_eligible=false`，不能被结果页当作正式结果。

## 方案

新增 `linux_vision_capture/npu/experimental_multiview.py`，包含两个纯主机能力：

1. `12x30` 调度生成器，产生 `0, 30, ..., 330`，禁止重复 `360`。
2. 从同一次完整 72 帧、5 度步进实验 manifest 中抽取四角和十二角子集，保证两组数据来自相同物体、曝光、标定和设备状态。

第一阶段不实现真实设备运动采集。后续得到明确实机授权后，再给该模块接入独立采集适配器；适配器不能复用生产 RT `scan4`，且必须先检查联动空闲、命令 ACK、实际角度、静止状态和故障状态。

## 数据合同

输入 manifest 每行至少包含：

- `session_id`、`object_id`、`condition_id`
- `angle_deg`、`image_path`、`depth_path`、`dense_npz_path`
- `label_path`、`calibration_sha256`
- 实际角度、运动前后快照和同步证据

抽取输出保留原始记录，不复制大文件，只写新的 JSONL 索引与摘要。输出必须记录：profile、期望角度、来源 manifest SHA256、选中记录 SHA256、缺帧/重复帧检查结果，以及 `formal_training_eligible=false`。

## NPU 标签

现有几何伪标签继续使用 `0=背景、1=物体、255=忽略`。新增实验只消费已有 `label_path`，不覆盖原始伪标签。

后续人工修订采用原始 640x480 掩码，并补充 `label_source`、`pseudo_label_sha256`、`annotator`、`reviewer`、`revision`。验证集和测试集必须使用人工最终标签，并按 `object_id` 分组，防止同一物体的不同 session 分散到训练集和测试集。

## A/B 指标

同一 72 帧来源分别生成四角和十二角输入，比较：

- 相对实测长宽高的 MAE 和最大绝对误差
- 多次子集重采样的结果标准差
- 配准残差、连通分量数量和点云覆盖率
- 平台/背景残留比例
- NPU 前景 IoU、边界 F1、ignore 比例和空台误报率

十二角只有在尺寸误差、重复性或覆盖率稳定优于四角，并且配准失败率没有上升时，才进入后续实机候选。

## 错误处理

- 缺少任一预期角度、同角度重复、角度不在 0.3 度容差内、来源 session 混用、标定哈希不一致时失败关闭。
- 0 度和 360 度视为同一环形角度，不允许同时出现。
- 任何实验输出均不得声称正式测量可用或正式训练合格。
- 输入文件只读；失败时不删除或覆盖来源数据。

## 测试

新增 `linux_vision_capture/tests/test_experimental_multiview.py`，按 TDD 覆盖：

- 十二角顺序和唯一性。
- 从 72 帧准确抽取十二角与四角。
- 乱序输入可规范化，缺帧、重复帧、错误步长和混合 session 必须拒绝。
- 环形角度和 0.3 度实际角度容差。
- 输出 provenance、哈希和非正式训练标记。
- 静态确认模块不导入 Dashboard 服务、不调用 RT linkage。

回归运行完整 Vision 测试，确认现有四角、正式 72 角训练采集和测量合同不变。

## 回退

该实验分支不会部署到板端。删除独立 worktree 或切回 `v1.0.0` 即可完全移除实验代码。`v1.0.0` 可恢复源码，但 AMP 镜像、Linux 已部署二进制、RKNN 模型和现场标定仍需另行归档才能实现整机二进制回退。
