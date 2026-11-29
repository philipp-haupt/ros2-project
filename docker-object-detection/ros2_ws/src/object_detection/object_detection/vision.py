import cv2
import numpy as np


def build_color_masks(rgb_image, min_saturation=70, min_value=35):
    """Return red and blue binary masks from an RGB image."""
    hsv = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2HSV)
    saturation = hsv[:, :, 1]
    value = hsv[:, :, 2]
    color_quality = (saturation >= min_saturation) & (value >= min_value)

    red = (
        ((hsv[:, :, 0] <= 12) | (hsv[:, :, 0] >= 168))
        & color_quality
    ).astype(np.uint8) * 255
    blue = (
        (hsv[:, :, 0] >= 90)
        & (hsv[:, :, 0] <= 140)
        & color_quality
    ).astype(np.uint8) * 255

    kernel = np.ones((3, 3), dtype=np.uint8)
    red = cv2.morphologyEx(red, cv2.MORPH_OPEN, kernel)
    blue = cv2.morphologyEx(blue, cv2.MORPH_OPEN, kernel)
    red = cv2.morphologyEx(red, cv2.MORPH_CLOSE, kernel)
    blue = cv2.morphologyEx(blue, cv2.MORPH_CLOSE, kernel)
    return red, blue


def component_centers(mask, min_area=80):
    """Return (u, v, component_mask) for each sufficiently large blob."""
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(
        mask, connectivity=8
    )
    components = []
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_AREA] < min_area:
            continue
        u, v = centroids[label]
        components.append((float(u), float(v), labels == label))
    return components


def valid_depth_median(depth_values):
    values = np.asarray(depth_values, dtype=np.float32)
    valid = values[np.isfinite(values) & (values > 0.0)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def pixel_to_camera(u, v, depth, camera_matrix):
    if len(camera_matrix) < 6:
        raise ValueError("Camera matrix must contain at least six entries")
    fx, fy = float(camera_matrix[0]), float(camera_matrix[4])
    cx, cy = float(camera_matrix[2]), float(camera_matrix[5])
    if fx <= 0.0 or fy <= 0.0 or depth <= 0.0:
        raise ValueError("Camera focal lengths and depth must be positive")
    return np.array(
        [(u - cx) * depth / fx, (v - cy) * depth / fy, depth],
        dtype=np.float64,
    )


def camera_to_world(point_camera, translation, rotation):
    """Transform a point using a ROS xyzw quaternion and camera translation."""
    qx, qy, qz, qw = (float(value) for value in rotation)
    norm = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0:
        raise ValueError("Camera extrinsics contain a zero quaternion")
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm

    point = np.asarray(point_camera, dtype=np.float64)
    q_vector = np.array([qx, qy, qz], dtype=np.float64)
    twice_cross = 2.0 * np.cross(q_vector, point)
    rotated = point + qw * twice_cross + np.cross(q_vector, twice_cross)
    return rotated + np.asarray(translation, dtype=np.float64)


def inside_sorting_workspace(x, z, minimum_x, maximum_x, minimum_z, maximum_z):
    return minimum_x <= x <= maximum_x and minimum_z <= z <= maximum_z
