from glob import glob
from setuptools import setup

name = "ball_balancer"
setup(
    name=name, version="1.0.0", packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml"]),
        ("share/" + name + "/launch", glob("launch/*.py")),
        ("share/" + name + "/worlds", glob("worlds/*.sdf")),
    ],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="Cagatay Ciydem", maintainer_email="cagatayciydem@std.iyte.edu.tr",
    description="Camera based ball balancing on a two-axis plate", license="MIT",
    entry_points={"console_scripts": [
        "vision = ball_balancer.vision:main",
        "controller = ball_balancer.controller:main",
        "remote = ball_balancer.remote:main",
        "experiment = ball_balancer.experiment:main",
        "compare = ball_balancer.compare:main",
    ]},
)
