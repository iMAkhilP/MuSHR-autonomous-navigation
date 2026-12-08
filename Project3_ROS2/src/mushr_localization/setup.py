from setuptools import setup

PACKAGE = "mushr_localization"

setup(
    name=PACKAGE, version="0.1.0", packages=[PACKAGE],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml"]),
        ("share/" + PACKAGE + "/launch", ["launch/pipeline.launch.py"]),
        ("share/" + PACKAGE + "/config", ["config/pipeline.yaml"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "wheel_odometry = mushr_localization.odometry:main",
        "localization = mushr_localization.localization:main",
        "rgb_perception = mushr_localization.rgb:main",
    ]},
)
