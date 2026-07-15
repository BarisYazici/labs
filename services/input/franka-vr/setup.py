from setuptools import setup

package_name = "franka_vr"

setup(
    name=package_name,
    version="0.1.0",
    package_dir={"": "src"},
    packages=["franka_vr"],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["src/franka_vr/launch/main.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Baris Yazici",
    maintainer_email="baris.yazici@franka.de",
    description="DROID VR teleop input for labs (Quest + stock mujoco IK).",
    license="MIT",
    entry_points={"console_scripts": ["vr_teleop_node = franka_vr.vr_teleop_node:main"]},
)
