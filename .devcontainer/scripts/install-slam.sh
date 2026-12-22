#!/usr/bin/env bash
set -euo pipefail

# GTSAM 4.3 has no wheel for Humble's Python 3.10. Keep its NumPy separate too.
pip3 install --no-cache-dir uv==0.9.18
export UV_PYTHON_INSTALL_DIR=/opt/uv-python
uv venv --allow-existing --managed-python --python 3.14 /opt/cone-slam
uv pip install --python /opt/cone-slam/bin/python gtsam==4.3.0 numpy==2.5.5 PyYAML==6.0.4
