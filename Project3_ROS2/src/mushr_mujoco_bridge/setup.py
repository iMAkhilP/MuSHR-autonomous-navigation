from setuptools import setup

PACKAGE = "mushr_mujoco_bridge"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=[PACKAGE],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml"]),
        ("share/" + PACKAGE + "/launch", ["launch/bridge.launch.py"]),
        ("share/" + PACKAGE + "/config", ["config/bridge.yaml"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["bridge = mushr_mujoco_bridge.node:main"]},
)
