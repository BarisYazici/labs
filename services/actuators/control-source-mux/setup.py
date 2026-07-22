from setuptools import find_packages, setup


package_name = "control_source_mux"

setup(
    name=package_name,
    version="0.1.0",
    package_dir={"": "src"},
    packages=find_packages(where="src"),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [f"resource/{package_name}"],
        ),
        (f"share/{package_name}", ["package.xml"]),
        (
            f"share/{package_name}/launch",
            ["src/control_source_mux/launch/main.launch.py"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Baris Yazici",
    maintainer_email="baris.yazici@franka.de",
    description="Watchdog-safe FR3 control-source multiplexer.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "control_source_mux_node = control_source_mux.mux_node:main"
        ]
    },
)
