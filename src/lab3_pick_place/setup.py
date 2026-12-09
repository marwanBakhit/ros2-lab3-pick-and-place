from setuptools import setup

package_name = "lab3_pick_place"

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
    description="Autonomous pick-and-place for the Lab 3 arm: FK/IK and the PickAndPlace action server.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "pick_and_place_server = lab3_pick_place.pick_and_place_server:main",
        ],
    },
)
