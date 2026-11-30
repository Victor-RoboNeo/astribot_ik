from teleop.controllers.MINK.mink_player import MinkRobot
from teleop.controllers.MINK.sdk_ik import FeedbackIK


HOME = {'astribot_torso': [.26, -.52, .26, 0.],
        'astribot_arm_left': [.133, -.566, -1.523, 1.822, -.556, -.084, .113],
        'astribot_arm_right': [-.133, -.566, 1.523, 1.822, .556, -.084, -.113]}
INITIAL = {f'{part}_joint_{i}': value for part, values in HOME.items()
           for i, value in enumerate(values, 1)}


def make_robot(initial_joints=None, *, balance=False):
    robot = MinkRobot('t1', INITIAL if initial_joints is None else initial_joints,
                      with_base=True, with_torso=True, limit_policy='urdf', balance=balance)
    FeedbackIK(robot)  # Match the SDK collector's commanded and frozen joints.
    return robot


def torso_position(robot):
    base = robot.configuration.get_transform_frame_to_world('chassis_base', 'body')
    return (base.inverse() @ robot.configuration.get_transform_frame_to_world(
        'astribot_torso_link_4', 'body')).translation()
