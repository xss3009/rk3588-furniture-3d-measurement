# RKNN-Toolkit2 2.3.2 可复现安装入口

本目录只负责 x86_64 Ubuntu 主机上的 RKNN-Toolkit2 模型转换环境，不访问开发板、SSH、串口或烧录接口。

## 固定环境

- RKNN-Toolkit2：`2.3.2`
- Python ABI：CPython `3.8`
- 默认 venv：`$HOME/.venvs/rknn-toolkit2-2.3.2`
- vendor wheel 大小：`41624212` 字节
- MD5：`4f60373d8ba5cae81e92da799cd9f281`
- SHA256：`13508573068e6011434ac64858a082234f783aeec2aee68fb9c140b65e1bf9bc`

wheel 体积较大，必须保存在仓库外并通过 `--wheel` 显式传入。不要把 wheel、venv、pip 缓存或构建产物复制到本仓库。

## 使用方法

以下示例使用仓库外的 wheel 路径：

```bash
cd /mnt/h/BiSai/26QianSai/06_github_upload_repo

WHEEL=$HOME/rknn-toolkit2/packages/x86_64/rknn_toolkit2-2.3.2-cp38-cp38-manylinux_2_17_x86_64.manylinux2014_x86_64.whl

# 只校验输入并打印计划，不创建或修改 venv。
PYTHONDONTWRITEBYTECODE=1 python3 -B tools/rknn/install_rknn_toolkit2_2_3_2.py \
  --wheel "$WHEEL" --dry-run

# 幂等安装。环境已完全匹配时直接返回，不执行 pip。
PYTHONDONTWRITEBYTECODE=1 python3 -B tools/rknn/install_rknn_toolkit2_2_3_2.py \
  --wheel "$WHEEL"

# 只校验 wheel 和现有 venv，不安装任何内容。
PYTHONDONTWRITEBYTECODE=1 python3 -B tools/rknn/install_rknn_toolkit2_2_3_2.py \
  --wheel "$WHEEL" --check
```

如需隔离验证，可显式指定其他目标，但正式入口默认值保持不变：

```bash
python3 -B tools/rknn/install_rknn_toolkit2_2_3_2.py \
  --wheel "$WHEEL" \
  --venv /tmp/rknn-toolkit2-2.3.2-test \
  --python python3.8 \
  --dry-run
```

## 安装与校验行为

1. 在任何 venv 操作前校验 wheel 的 size、MD5、SHA256、发行名和内部版本元数据。
2. wheel 或 venv 路径若位于本仓库内，脚本会在 hash、venv 和 pip 操作前拒绝执行。
3. 使用 `requirements-py38.lock` 安装已验证环境的精确依赖版本，再以 `--no-deps --force-reinstall` 安装 vendor wheel。
4. 固定并校验 `pip==25.0.1`、全部锁定依赖和 `rknn-toolkit2==2.3.2`。
5. 执行 `from rknn.api import RKNN` smoke test 和 `python -m pip check`。
6. 已有路径若不是可识别的 venv，或 Python ABI 不是 3.8，脚本会失败退出，不删除或覆盖目录。

全新安装需要访问 `https://pypi.org/simple` 和 PyTorch CPU wheel 索引下载锁定依赖。锁文件固定版本，但未保存第三方依赖 wheel 及其哈希；离线或更强供应链复现需要在仓库外维护经过哈希校验的 wheelhouse。

## 项目主机预检

安装器只做 Toolkit2 环境校验。项目的 ONNX 和 RKNN 转换预检可继续使用同一 venv；这两个命令均为主机侧检查，不连接板端：

```bash
cd /mnt/h/BiSai/26QianSai/06_github_upload_repo/linux_vision_capture
$HOME/.venvs/rknn-toolkit2-2.3.2/bin/python -B -m npu.export_onnx --check
$HOME/.venvs/rknn-toolkit2-2.3.2/bin/python -B -m npu.convert_rknn --check
```
