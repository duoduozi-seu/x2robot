from glob import glob
import os
from setuptools import find_packages, setup

package_name = "grasp_box_executor"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="SEU Robotics",
    maintainer_email="xr@seu.edu.cn",
    description="EX001 货架抓取系统末端执行控制层与键盘 TCP 遥操调试工具",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            # 键盘 TCP 笛卡尔遥操与末端控制模块调试工具
            "keyboard_tcp_teleop = grasp_box_executor.keyboard_tcp_teleop:main",
        ],
    },
)
