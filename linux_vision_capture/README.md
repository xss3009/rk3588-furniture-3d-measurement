# Linux Vision Capture

该目录包含 ASUS Xtion Pro Live RGB-D 采集、点云生成、四角度 session 管理和 C++ RGA/MPP MJPEG 推流代码。

重点文件：

- `capture_session.py`：四角度采集和 `session.json` 元数据管理。
- `xtion_pointcloud_capture.py`：RGB/Depth/PLY 单帧采集。
- `cpp/xtion_rga_mpp_mjpeg.cpp`：OpenNI2 + RGA/MPP 图像流服务。
- `tests/`：采集流程和几何处理测试。
