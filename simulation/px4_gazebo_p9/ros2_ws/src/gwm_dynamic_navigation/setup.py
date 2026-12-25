from setuptools import find_packages, setup

setup(name="gwm_dynamic_navigation", version="0.9.0", packages=find_packages(exclude=["test"]),
      data_files=[("share/ament_index/resource_index/packages", ["resource/gwm_dynamic_navigation"]),
                  ("share/gwm_dynamic_navigation", ["package.xml"])],
      install_requires=["setuptools"], tests_require=["pytest"],
      entry_points={"console_scripts": ["p9_control = gwm_dynamic_navigation.p9_control_node:main",
                                        "p9_perception = gwm_dynamic_navigation.p9_perception_node:main"]})
