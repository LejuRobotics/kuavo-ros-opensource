from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(
    packages=["robot_competition", "robot_competition.common", "robot_competition.tasks"],
    package_dir={"": "python"}))
