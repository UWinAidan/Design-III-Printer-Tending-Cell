from glob import glob
from setuptools import setup

setup(
    name="ur5_printer_cell", version="0.1.0", packages=["ur5_printer_cell"],
    package_data={"ur5_printer_cell": ["assets/*"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/ur5_printer_cell"]),
        ("share/ur5_printer_cell", ["package.xml"]),
        ("share/ur5_printer_cell/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="Ben Recker", maintainer_email="119338022+Benrecker@users.noreply.github.com",
    description="UR5 printer tending simulation", license="Proprietary",
    entry_points={"console_scripts": ["cell = ur5_printer_cell.node:main"]},
)
