"""Run the graph tests with GTSAM's interpreter while colcon uses Humble's."""
import os
from pathlib import Path
import subprocess


def test_graph_slam():
    package = Path(__file__).resolve().parents[1]
    subprocess.run(
        ['/opt/cone-slam/bin/python', '-P', str(package / 'test/check_graph_slam.py'), '-v'],
        env=dict(os.environ, PYTHONPATH=str(package)), check=True,
    )
