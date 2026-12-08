from setuptools import setup

PACKAGE = "mushr_autonomy"

setup(
    name=PACKAGE, version="0.1.0", packages=[PACKAGE],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml"]),
        ("share/" + PACKAGE + "/launch", ["launch/autonomy.launch.py"]),
        ("share/" + PACKAGE + "/config", ["config/autonomy.yaml", "config/localization.yaml",
                                        "config/bridge.yaml"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["autonomy = mushr_autonomy.node:main"]},
)
