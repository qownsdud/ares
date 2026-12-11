from setuptools import find_packages, setup

package_name = "ares_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/path_follower.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="팀원2",
    maintainer_email="todo@example.com",
    description="ARES Go2 경로 추종(Pure Pursuit)과 보행 브리지용 속도 명령 처리",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "path_follower = ares_control.path_follower_node:main",
            "fake_go2 = ares_control.fake_go2_node:main",
        ],
    },
)
