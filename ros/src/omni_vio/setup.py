from setuptools import setup

package_name = "omni_vio"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Fernando",
    description="omni-robot stereo VIO (proposal): OpenVINS on the VIO pair, its health, the EKF's gate, drift and slip",
    license="Proprietary",
    entry_points={"console_scripts": ["vio_monitor = omni_vio.vio_node:main", "vio_view = omni_vio.view_node:main"]},
)
