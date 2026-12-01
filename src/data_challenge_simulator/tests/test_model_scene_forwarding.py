"""Resolve the real launch chain without starting ROS nodes."""
from pathlib import Path
import pytest

PACKAGE = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("task", [1, 2, 3])
def test_generated_scene_reaches_the_mujoco_parameter(task):
    import roslaunch
    scene = PACKAGE / "models/biped_s400062/xml/task{}.xml".format(task)
    # A different spelling makes falling back to the default path detectable.
    supplied = str(scene.parent / ".." / "xml" / scene.name)
    config = roslaunch.config.ROSLaunchConfig()
    loader = roslaunch.xmlloader.XmlLoader()
    loader.load(str(PACKAGE / "launch/load_kuavo_mujoco_model{}.launch".format(task)),
                config, argv=["legged_robot_scene:=" + supplied,
                              "initial_base_x:=0.123", "initial_base_y:=-0.456"],
                verbose=False)
    assert config.params["/legged_robot_scene_param"].value == supplied
    assert config.params["/task_initial_base_x"].value == pytest.approx(0.123)
    assert config.params["/task_initial_base_y"].value == pytest.approx(-0.456)
