from setuptools import setup

package = "fleet_radio"

setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
        ("share/" + package + "/examples", ["examples/radio.yaml"]),
    ],
    install_requires=["setuptools", "numpy", "PyYAML"],
    extras_require={"bag": ["rosbags>=0.11.5", "matplotlib"],
                    "dev": ["rosbags>=0.11.5", "matplotlib", "pytest"]},
    python_requires=">=3.10",
    zip_safe=True,
    author="Muhammad Imad",
    maintainer="Muhammad Imad",
    maintainer_email="61491400+imdsafi09@users.noreply.github.com",
    description="A radio between robots: range, walls, limited bandwidth and lost packets.",
    license="MIT",
    entry_points={"console_scripts": ["fleet-radio = fleet_radio.cli:main",
                                      "relay = fleet_radio.node:main"]},
)
