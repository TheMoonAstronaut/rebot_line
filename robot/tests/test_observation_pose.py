import numpy as np

from rebot_line_robot.commissioning.observation_pose import projected_visibility


def test_projection_counts_points_behind_camera_and_outside_image_as_hidden():
    distances = np.array([[5, 0, 4], [3, 3, 3]], dtype=np.float32)
    points = np.array([[0, 0, 1], [1, 0, 1], [3, 0, 1], [0, 0, -1], [0, 0, 0]])

    result = projected_visibility(points, np.eye(4), np.eye(3), distances)

    assert result == {"visible_fraction": 0.2, "distance_p10_px": 0.0}
