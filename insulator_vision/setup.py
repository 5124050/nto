from catkin_pkg.python_setup import generate_distutils_setup
from setuptools import setup

package_name = "insulator_vision"

setup_args = generate_distutils_setup(
    packages=[package_name],
    package_dir={"": "."},
    scripts=[],
)

setup(**setup_args)
