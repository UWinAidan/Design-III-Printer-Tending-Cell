from setuptools import setup

setup(
    name="cell_control", version="0.1.0", packages=["cell_control"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/cell_control"]),
                ("share/cell_control", ["package.xml"])],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="Ben Recker", maintainer_email="119338022+Benrecker@users.noreply.github.com",
    description="Hardware-independent printer-cell sequence and simulator", license="Proprietary",
)
