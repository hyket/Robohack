from setuptools import setup


setup(
    name="go1_driver",
    version="0.1.0",
    packages=["go1_driver"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/go1_driver"]),
        ("share/go1_driver", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    maintainer="Robohack team",
    maintainer_email="hyket@users.noreply.github.com",
    description="ROS 2 telemetry driver for the physical Unitree Go1.",
    license="Apache-2.0",
    entry_points={"console_scripts": ["go1_driver = go1_driver.node:main", "manual_mapping = go1_driver.manual_mapping:main"]},
)
