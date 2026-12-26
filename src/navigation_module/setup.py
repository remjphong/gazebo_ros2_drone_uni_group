from setuptools import find_packages, setup

package_name = "navigation_module"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/navigation_config.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Ngo",
    maintainer_email="ngo@dronefarm.local",
    description="A* path planner and S02 /navigation/status publisher",
    license="MIT",
    entry_points={
        "console_scripts": [
            "navigation_node = navigation_module.navigation_node:main",
        ],
    },
)
