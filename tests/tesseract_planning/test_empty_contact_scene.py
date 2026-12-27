"""An empty collision scene still has one answer per requested state."""

from tesseract_robotics.environment import Environment
from tesseract_robotics.planning import Robot

from .test_robot_contacts import LOCATOR, SPHERES_SRDF

EMPTY_SLIDE = """
<robot name="spheres" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="true">
  <link name="world"/>
  <link name="carriage"/>
  <joint name="slide" type="prismatic">
    <parent link="world"/><child link="carriage"/>
    <axis xyz="1 0 0"/>
    <limit lower="-1" upper="1" velocity="1" effort="1"/>
  </joint>
</robot>
"""


def test_empty_scene_has_an_answer_for_every_state(discrete_manager_name: str) -> None:
    env = Environment()
    assert env.init(EMPTY_SLIDE, SPHERES_SRDF, LOCATOR)
    assert env.setActiveDiscreteContactManager(discrete_manager_name)
    robot = Robot(env, LOCATOR)
    names = ["slide"]
    assert robot.contacts_each([], joint_names=names) == ()
    assert robot.contacts_each([[0.5]], joint_names=names) == ((),)
    assert robot.contacts_each([[0.5], [0.0], [0.5]], joint_names=names) == ((), (), ())
    assert robot.contacts({"slide": 0.5}) == ()
    assert robot.get_state()["slide"] == 0.0
