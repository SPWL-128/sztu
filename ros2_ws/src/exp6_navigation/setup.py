from setuptools import find_packages, setup

package_name = "exp6_navigation"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="exp6",
    maintainer_email="exp6@example.com",
    description="exp6 navigation skill and M2 runtime monitor.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "navigate_server = exp6_navigation.navigate_server:main",
            "runtime_monitor = exp6_navigation.runtime_monitor:main",
            "body_to_base = exp6_navigation.body_to_base:main",
            "initial_pose_bootstrap = "
            "exp6_navigation.initial_pose_bootstrap:main",
        ],
    },
)
