from glob import glob
from os.path import relpath
from pathlib import Path
from setuptools import setup

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
setup(
    name="printer_tending_demo", version="0.1.0", packages=["printer_tending_demo"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/printer_tending_demo"]),
        ("share/printer_tending_demo", ["package.xml"]),
        ("share/printer_tending_demo/launch", glob("launch/*.launch.py")),
        ("share/printer_tending_demo/config", glob("config/*.json")),
        ("share/printer_tending_demo/config/data", [
            relpath(REPO / "code/plate_parsing/results/gcode_plate.json", HERE),
            relpath(REPO / "cad/TESTING,1,2.gcode.3mf", HERE),
        ]),
    ],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="Ben Recker", maintainer_email="119338022+Benrecker@users.noreply.github.com",
    description="ROS 2 printer tending simulation", license="Proprietary",
    entry_points={"console_scripts": [
        "sim_world = printer_tending_demo.nodes:world_main",
        "printer = printer_tending_demo.nodes:printer_main",
        "robot = printer_tending_demo.nodes:robot_main",
        "vision = printer_tending_demo.nodes:vision_main",
        "controller = printer_tending_demo.nodes:controller_main",
        "servo_diagnostic = printer_tending_demo.servo_diagnostic:main",
        "ee_servo_control = printer_tending_demo.ee_servo_control:main",
        "manual_claw = printer_tending_demo.manual_claw:main",
    ]},
)
