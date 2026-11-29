from setuptools import find_packages, setup

package_name = "exp6_skill_server"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="exp6",
    maintainer_email="exp6@example.com",
    description="Generic skill gateway for the exp6 pick-and-place mission",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "skill_server = exp6_skill_server.skill_server:main",
    ]},
)
