from setuptools import setup

package_name = "lab3_arm_control"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="student",
    maintainer_email="student@example.com",
    description="Python nodes for the Lab 3 arm: trajectory publisher, slider GUI and serial hardware bridge.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "trajectory_publisher = lab3_arm_control.trajectory_publisher:main",
            "slider_gui = lab3_arm_control.slider_gui:main",
            "hardware_bridge = lab3_arm_control.hardware_bridge:main",
        ],
    },
)
