# RGB-D 采集与点云处理

本目录包含 ASUS Xtion Pro Live RGB-D 采集、四角度会话管理、点云生成与融合、RGA 图像流和 RKNN 推理接口。

代码入口：

- `capture_session.py`：四角度采集和 `session.json` 元数据管理。
- `xtion_pointcloud_capture.py`：RGB、Depth、Depth Raw 和 PLY 同步采集。
- `turntable_scan.py`：转盘区域裁剪、角度补偿和点云拼接。
- `cpp/xtion_rga_mpp_mjpeg.cpp`：OpenNI2 + RGA/MPP 图像流服务。
- `rknn_runtime/`：RKNN 前景识别/分割运行接口。
- `tests/`：采集流程、相机恢复和点云几何测试。
