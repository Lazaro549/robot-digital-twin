from setuptools import setup
package_name = "robot_digital_twin_bridge"
setup(name=package_name, version="0.1.0", packages=[package_name],
      data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                  ("share/" + package_name, ["package.xml"])],
      install_requires=["setuptools", "websocket-client"], zip_safe=True,
      maintainer="Robot Digital Twin", maintainer_email="maintainer@example.com",
      description="Read-only telemetry bridge", license="MIT",
      entry_points={"console_scripts": ["telemetry_bridge = robot_digital_twin_bridge.node:main"]})