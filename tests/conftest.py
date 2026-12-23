"""pytest 公共配置：将 grasp_box 与同级包根目录加入 sys.path 并提供真源配置路径。"""

from pathlib import Path
from unittest.mock import patch
import sys

import pytest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
SRC_ROOT = PROJECT_ROOT.parent
for _p in (
    SRC_ROOT,
    PROJECT_ROOT,
    SRC_ROOT / "seu_moveit_bringup",
    SRC_ROOT / "seu_task_manager",
):
    if _p.is_dir() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))


@pytest.fixture(scope="session")
def project_root() -> Path:
    return PROJECT_ROOT


@pytest.fixture(scope="session")
def calibration_path() -> Path:
    return PROJECT_ROOT / "config" / "head_camera_calibration.yaml"


@pytest.fixture(scope="session")
def shelf_layout_path() -> Path:
    return PROJECT_ROOT / "config" / "coffee_shelf_layout.yaml"


@pytest.fixture(scope="session")
def pipeline_config_path() -> Path:
    return PROJECT_ROOT / "config" / "grasp_pipeline.yaml"


@pytest.fixture(autouse=True)
def mock_navigation():
    """模拟机械臂的抓取测试也不得向真机发送导航目标。"""
    with patch("navigation.navigator.Navigator.navigate_to", autospec=True) as navigate:
        yield navigate
