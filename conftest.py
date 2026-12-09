import pytest


@pytest.hookimpl(tryfirst=True)
def pytest_ignore_collect(collection_path):
    # Jazzy's launch_testing hook can return False before pytest reads collect_ignore.
    if collection_path.name == "grasp_box_executor_disabled":
        return True
