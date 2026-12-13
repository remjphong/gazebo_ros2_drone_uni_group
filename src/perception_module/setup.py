from setuptools import find_packages, setup

package_name = "perception_module"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/perception_config.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Khanh",
    maintainer_email="khanh@dronefarm.local",
    description="HSV crop disease detection and S02 target publisher",
    license="MIT",
    entry_points={
        "console_scripts": [
            "perception_node = perception_module.perception_node:main",
        ],
    },
)
