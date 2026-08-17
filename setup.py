import glob
import os

from setuptools import find_packages, setup

package_name = "neroarm_control"


def package_files(relative_dir):
    return [
        path
        for path in glob.glob(os.path.join(relative_dir, "*"))
        if os.path.isfile(path)
    ]


def package_tree(relative_dir):
    data_files = []
    for root, _, files in os.walk(relative_dir):
        if not files:
            continue
        source_files = [os.path.join(root, filename) for filename in files]
        destination = os.path.join("share", package_name, root)
        data_files.append((destination, source_files))
    return data_files


setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), package_files("launch")),
        (os.path.join("share", package_name, "config"), package_files("config")),
        (os.path.join("share", package_name, "urdf"), package_files("urdf")),
    ] + package_tree("agx_arm_urdf"),
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="yang",
    maintainer_email="yang@todo.todo",
    description="Nero arm driver and RViz simulation with side-mounted base transforms.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "neroarm_driver = neroarm_control.neroarm_driver:main",
            "neroarm_sim = neroarm_control.neroarm_sim:main",
            "neroarm_command = neroarm_control.neroarm_command:main",
            "neroarm_dance = neroarm_control.neroarm_dance:main",
        ],
    },
)
