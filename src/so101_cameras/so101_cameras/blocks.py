"""Find blue blocks in an overhead image and put them on the table plane in base_link.

Pure functions (numpy + cv2 only) so they can be tested without ROS.
"""
import cv2
import numpy as np

# Blocks measured H 117, S 105, V 160 in the lab light. The arm's blue base has the same
# colour, so colour alone cannot tell them apart: the size and the workspace filters do.
HSV_LOW = (105, 60, 60)
HSV_HIGH = (130, 255, 255)


def find_blobs(bgr, area_min=600, area_max=3000, min_fill=0.4):
    """Blue blobs sized like a block: dicts with centroid, area and the 4 corners of the box."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.morphologyEx(cv2.inRange(hsv, HSV_LOW, HSV_HIGH), cv2.MORPH_OPEN,
                            np.ones((3, 3), np.uint8))
    n, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
    blobs = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if not area_min <= area <= area_max or area < min_fill * w * h:
            continue
        pts = np.argwhere(labels == i)[:, ::-1].astype(np.float32)
        box = cv2.boxPoints(cv2.minAreaRect(pts))
        blobs.append({'px': centroids[i], 'area': int(area), 'box': box})
    return blobs


def pixel_to_plane(px, K, D, T_base_cam, plane_point, plane_normal):
    """Pixel(s) (N,2) -> points (N,3) in base_link where the viewing ray meets the plane."""
    px = np.asarray(px, np.float64).reshape(-1, 1, 2)
    K, D = np.asarray(K, np.float64), np.asarray(D, np.float64)
    ray = cv2.undistortPoints(px, K, D).reshape(-1, 2)
    d_cam = np.hstack([ray, np.ones((len(ray), 1))])
    R, o = T_base_cam[:3, :3], T_base_cam[:3, 3]
    d = d_cam @ R.T
    n = np.asarray(plane_normal, np.float64)
    s = (n @ (np.asarray(plane_point, np.float64) - o)) / (d @ n)
    return o + s[:, None] * d


def block_pose(blob, K, D, T_base_cam, table_point, table_normal, block_size):
    """(x, y, z, yaw) of a blob: centre at mid-height of the block, yaw modulo 90 degrees."""
    n = np.asarray(table_normal, np.float64)
    n = n / np.linalg.norm(n)
    mid = np.asarray(table_point, np.float64) + n * block_size / 2
    centre = pixel_to_plane(blob['px'], K, D, T_base_cam, mid, n)[0]
    corners = pixel_to_plane(blob['box'], K, D, T_base_cam, mid, n)
    e = corners[1] - corners[0]
    yaw = np.arctan2(e[1], e[0]) % (np.pi / 2)
    if yaw > np.pi / 4:
        yaw -= np.pi / 2
    return (*centre, yaw)
