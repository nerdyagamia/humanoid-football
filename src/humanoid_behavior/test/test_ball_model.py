"""The trained model on pictures from the real ESP32-CAM, and the size check behind it."""
import math
import pathlib

import cv2
import pytest
from field_camera import head_camera
from humanoid_behavior.ball_model import BallModel
from humanoid_behavior.perception_node import save_tilt
from humanoid_behavior.vision import (Camera, VisionConfig, focal_from_fov, pick_ball,
                                      rotation_from_tilt, tilt_from_ball)

HERE = pathlib.Path(__file__).resolve().parent
CFG = VisionConfig()


@pytest.fixture(scope='module')
def model():
    return BallModel(str(HERE.parent / 'models' / 'ballgoal_yolo11n.onnx'))


def camera(tilt=35.0):
    f = focal_from_fov(320, 65)
    return Camera(f, f, 160, 120, rotation_from_tilt(math.radians(tilt)), (0.028, 0.0, 0.350))


def pixel(cam, x, y):
    p = cam.rotation.T @ ((x, y, CFG.ball_radius) - cam.position)
    return cam.fx * p[0] / p[2] + cam.cx, cam.fy * p[1] / p[2] + cam.cy, cam.fx * CFG.ball_radius / p[2]


def test_real_picture(model):
    image = cv2.imread(str(HERE / 'pictures' / 'table2.jpg'))[::2, ::2]
    found = model.find(image)
    assert math.dist(found[0][1:3], (156, 141)) < 5 and found[0][0] > 0.8


def test_rotation_is_the_urdf_one():
    assert rotation_from_tilt(math.radians(35)) == pytest.approx(head_camera(320, 240, 65)[0].rotation, abs=1e-3)


def test_only_a_ball_of_the_right_size():
    cam = camera()
    for x, y in ((0.3, 0.0), (0.5, 0.1), (0.8, -0.2)):
        u, v, r = pixel(cam, x, y)
        chair, lamp = (0.95, u, v, 3 * r), (0.9, 100, 2, 14)          # surer, but no ball
        assert pick_ball([chair, lamp, (0.6, u, v, r)], cam, CFG)[:2] == pytest.approx((x, y), abs=1e-6)
        assert pick_ball([chair, lamp], cam, CFG) is None


def test_tilt_from_one_ball(tmp_path):
    for real in (20, 35, 50):
        v = pixel(camera(real), 0.40, 0.0)[1]
        assert math.degrees(tilt_from_ball(v, 0.40, camera(), CFG.ball_radius)) == pytest.approx(real)
    f = tmp_path / 'robot.yaml'
    f.write_text('camera_z: 0.35\ncamera_tilt_deg: 35.0       # how far\n')
    save_tilt(str(f), 41.26)
    assert f.read_text() == 'camera_z: 0.35\ncamera_tilt_deg: 41.3       # how far\n'
