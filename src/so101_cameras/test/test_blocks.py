import cv2
import numpy as np

from so101_cameras.blocks import block_pose, find_blobs, pixel_to_plane

K = np.array([[770., 0, 640], [0, 770., 360], [0, 0, 1]])
D = np.array([-0.4, 0.19, 0, 0, -0.05])
# camera 0.5 m above the point (0.3, 0, 0) looking straight down (optical z = base -z, x = base x)
T = np.eye(4)
T[:3, :3] = np.diag([1., -1., -1.])
T[:3, 3] = [0.3, 0.0, 0.5]
TABLE, UP = [0, 0, 0], [0, 0, 1]


def project(p):
    pc = np.linalg.inv(T) @ np.append(p, 1)
    return cv2.projectPoints(pc[:3].reshape(1, 1, 3), np.zeros(3), np.zeros(3), K, D)[0].ravel()


def test_pixel_to_plane_inverts_projection():
    for p in ([0.3, 0, 0], [0.45, 0.2, 0], [0.15, -0.2, 0.02]):
        got = pixel_to_plane(project(p), K, D, T, [0, 0, p[2]], UP)[0]
        assert np.allclose(got, p, atol=1e-4)


def test_finds_blocks_and_ignores_big_and_small_blue():
    img = np.full((720, 1280, 3), 220, np.uint8)
    blue = (170, 100, 40)  # BGR, H ~117
    cv2.rectangle(img, (300, 300), (340, 340), blue, -1)     # block
    cv2.rectangle(img, (800, 400), (840, 440), blue, -1)     # block
    cv2.rectangle(img, (900, 500), (1000, 600), blue, -1)    # arm base: too big
    cv2.rectangle(img, (100, 100), (110, 110), blue, -1)     # speck
    blobs = find_blobs(img)
    assert sorted(round(b['px'][0]) for b in blobs) == [320, 820]


def test_block_pose_centre_and_yaw():
    p = block_pose({'px': np.array(project([0.4, 0.1, 0.01])),
                    'box': np.array([project(c) for c in
                                     ([0.39, 0.09, 0.01], [0.41, 0.09, 0.01],
                                      [0.41, 0.11, 0.01], [0.39, 0.11, 0.01])])},
                   K, D, T, TABLE, UP, 0.02)
    assert np.allclose(p[:3], [0.4, 0.1, 0.01], atol=1e-4)
    assert abs(p[3]) < 1e-3
