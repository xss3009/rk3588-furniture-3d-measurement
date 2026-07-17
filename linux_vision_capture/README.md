# RGB-D 采集与点云处理

本目录包含 ASUS Xtion Pro Live RGB-D 采集、四角度会话管理、点云生成与融合、RGA 图像流和 RKNN 推理接口。

代码入口：

- `capture_session.py`：四角度采集和 `session.json` 元数据管理。
- `xtion_pointcloud_capture.py`：RGB、Depth、Depth Raw 和 PLY 同步采集。
- `turntable_scan.py`：四帧统一到转盘坐标系，验证角度符号和四帧配准连通性，剔除底板/背景，并输出立正点云。
- `measure_aabb.py`：体素/统计滤波后的 AABB 与百分位 AABB 尺寸计算。
- `cpp/xtion_rga_mpp_mjpeg.cpp`：OpenNI2 + RGA/MPP 图像流服务。
- `rknn_runtime/`：RKNN 前景识别/分割运行接口。
- `npu/formal_collector.py`：按 5°/72 帧、三曝光、每曝光 2-3 圈采集正式 RGB-D/NPU 训练数据，并生成稠密 NPZ、标定快照、伪标签和带 `label_path` 的 manifest。
- `tests/`：采集流程、相机恢复和点云几何测试。

四角度结果统一使用 `turntable_upright_xyz_mm` 坐标系，尺寸映射固定为长度=X、宽度=Z、高度=Y。高度相对标定转盘平面 `Y=0` 计算；`Y<=5 mm` 的底板安全带不进入前景。尺寸和真实翘曲度只在 NPU 前景、四帧配准和质量门全部通过后发布，否则 `measurement.json` 会持久化 `state=unavailable`，所有不可用数值保持 `null`。

新采集、RT linkage 四角度、legacy 四角度和 merge-current 共用同一测量持久化路径。旧会话缺少会话级标定快照时不会套用当前标定冒充历史结果，而是保留原 PLY 并写入明确的 unavailable 原因。
