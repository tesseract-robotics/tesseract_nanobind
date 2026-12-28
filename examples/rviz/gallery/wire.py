"""Map native world-from-link transforms to ROS (metres and xyzw)."""

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Pose, Quaternion, Transform, TransformStamped, Vector3
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from tesseract_robotics.common import Isometry3d, Quaterniond
from tesseract_robotics.state_solver import SceneState
from tf2_msgs.msg import TFMessage

WORLD = "world"
SCENE = "/tesseract/scene"
PATH = "/tesseract/path"
TF = "/tf"
JOINTS = "/tesseract/joint_states"
TARGET = "/tesseract/target"


def frame(link: str) -> str:
    """Keep simulated geometry separate from physical robot frames."""
    return f"tesseract/{link}"


def rotation(iso: Isometry3d) -> Quaternion:
    q = Quaterniond(iso.rotation)
    return Quaternion(x=q.x, y=q.y, z=q.z, w=q.w)


def visual_pose(link_from_visual: Isometry3d) -> Pose:
    x, y, z = link_from_visual.translation
    return Pose(
        position=Point(x=float(x), y=float(y), z=float(z)), orientation=rotation(link_from_visual)
    )


def transforms(state: SceneState, stamp: Time) -> TFMessage:
    """Use one parent throughout a grasp, even when the Tesseract joint changes."""
    header = Header(frame_id=WORLD, stamp=stamp)
    links = []
    for name, iso in state.link_transforms.items():
        x, y, z = iso.translation
        links.append(
            TransformStamped(
                header=header,
                child_frame_id=frame(name),
                transform=Transform(
                    translation=Vector3(x=float(x), y=float(y), z=float(z)), rotation=rotation(iso)
                ),
            )
        )
    return TFMessage(transforms=links)


def joints(state: SceneState, stamp: Time) -> JointState:
    values = state.joints
    return JointState(header=Header(stamp=stamp), name=list(values), position=list(values.values()))
