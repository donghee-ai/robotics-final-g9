"""Leader (LeRobot units) -> URDF radians mapping used by so101_teleop."""
import math

from final_mission.so101_teleop import leader_to_rad

ONES, ZEROS = [1.0] * 5, [0.0] * 5


def test_zero_and_degrees():
    pos = {"shoulder_pan": 0.0, "shoulder_lift": 90.0, "elbow_flex": -45.0, "wrist_flex": 10.0, "wrist_roll": 0.0, "gripper": 0.0}
    q = leader_to_rad(pos, ONES, ZEROS, -10.0, 100.0)
    assert q["shoulder_pan"] == 0.0
    assert math.isclose(q["shoulder_lift"], math.pi / 2)
    assert math.isclose(q["elbow_flex"], -math.pi / 4)
    assert math.isclose(q["gripper"], math.radians(-10.0))       # leader gripper 0 -> lower end


def test_sign_offset_and_gripper_span():
    pos = {"shoulder_pan": 20.0, "shoulder_lift": 0.0, "elbow_flex": 0.0, "wrist_flex": 0.0, "wrist_roll": 0.0, "gripper": 50.0}
    q = leader_to_rad(pos, [-1.0, 1, 1, 1, 1], [5.0, 0, 0, 0, 0], -10.0, 100.0)
    assert math.isclose(q["shoulder_pan"], math.radians(-15.0))  # -20 + 5
    assert math.isclose(q["gripper"], math.radians(45.0))        # halfway between -10 and 100
