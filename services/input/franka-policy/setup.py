from setuptools import setup

package_name = "franka_policy"

setup(
    name=package_name,
    version="0.1.0",
    package_dir={"": "src"},
    packages=["franka_policy", "franka_policy.transport"],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["src/franka_policy/launch/main.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Baris Yazici",
    maintainer_email="baris.yazici@franka.de",
    description="Remote ACT inference input for labs (drives FR3 from a remote policy; reuses franka-vr IK).",
    license="MIT",
    entry_points={"console_scripts": ["policy_inference_node = franka_policy.policy_inference_node:main"]},
)
