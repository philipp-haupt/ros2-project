import cv2
import numpy as np


def build_color_masks(rgb_image, min_saturation=70, min_value=35):
    """Create binary masks for red and blue objects from an RGB image."""
    # Convert RGB to HSV so color detection is less sensitive to lighting/shading.
    # Note: OpenCV stores Hue in [0, 179], Saturation in [0, 255], Value in [0, 255].
    hsv = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2HSV)
    hue = hsv[:, :, 0]
    saturation = hsv[:, :, 1]
    value = hsv[:, :, 2]

    # Ignore gray/white/dark background pixels (e.g. table surface and shadows)
    color_quality = (saturation >= min_saturation) & (value >= min_value)

    # Red wraps around the 0/180 boundary in the HSV hue circle, so we need two ranges
    red = (
        ((hue <= 12) | (hue >= 168))
        & color_quality
    ).astype(np.uint8) * 255

    # Blue sits around H=120 in OpenCV's [0, 179] hue scale
    blue = (
        (hue >= 90)
        & (hue <= 140)
        & color_quality
    ).astype(np.uint8) * 255

    # Morphology: OPEN removes small isolated noise pixels, CLOSE fills small gaps inside objects
    kernel = np.ones((3, 3), dtype=np.uint8)
    red = cv2.morphologyEx(red, cv2.MORPH_OPEN, kernel)
    blue = cv2.morphologyEx(blue, cv2.MORPH_OPEN, kernel)
    red = cv2.morphologyEx(red, cv2.MORPH_CLOSE, kernel)
    blue = cv2.morphologyEx(blue, cv2.MORPH_CLOSE, kernel)
    return red, blue


def component_centers(mask, min_area=80):
    """Return (u, v, component_mask) for each sufficiently large connected blob."""
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(
        mask, connectivity=8
    )
    components = []
    # Label 0 is the background, so start at 1
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_AREA] < min_area:
            continue
        u, v = centroids[label]
        components.append((float(u), float(v), labels == label))
    return components


def valid_depth_median(depth_values):
    """Compute the median over valid, positive depth pixels to reject outliers."""
    values = np.asarray(depth_values, dtype=np.float32)
    valid = values[np.isfinite(values) & (values > 0.0)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def pixel_to_camera(u, v, depth, camera_matrix):
    """Back-project pixel (u, v) with depth d into the 3D camera frame (pinhole model)."""
    if len(camera_matrix) < 6:
        raise ValueError("Camera matrix must contain at least six entries")
    # CameraInfo.k is row-major 3x3: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
    fx, fy = float(camera_matrix[0]), float(camera_matrix[4])
    cx, cy = float(camera_matrix[2]), float(camera_matrix[5])
    if fx <= 0.0 or fy <= 0.0 or depth <= 0.0:
        raise ValueError("Camera focal lengths and depth must be positive")
    return np.array(
        [(u - cx) * depth / fx, (v - cy) * depth / fy, depth],
        dtype=np.float64,
    )


def camera_to_world(point_camera, translation, rotation):
    """Transform a 3D point from camera frame to robot 'world' frame (p_world = R * p_cam + t)."""
    qx, qy, qz, qw = (float(value) for value in rotation)
    norm = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0:
        raise ValueError("Camera extrinsics contain a zero quaternion")
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm

    # Rotate vector p using unit quaternion q = (qw, q_vec):
    # p' = p + 2 * qw * (q_vec x p) + 2 * q_vec x (q_vec x p)
    point = np.asarray(point_camera, dtype=np.float64)
    q_vector = np.array([qx, qy, qz], dtype=np.float64)
    twice_cross = 2.0 * np.cross(q_vector, point)
    rotated = point + qw * twice_cross + np.cross(q_vector, twice_cross)
    return rotated + np.asarray(translation, dtype=np.float64)


def inside_sorting_workspace(
    x,
    y,
    z,
    minimum_x,
    maximum_x,
    minimum_y,
    maximum_y,
    minimum_z,
    maximum_z,
):
    """Check whether a world point lies inside the detection search area between the bins."""
    # Per workcell spec: x in [-0.25, 0.25], y in [0.20, 0.80], z in [0.005, 0.15]
    return (
        minimum_x <= x <= maximum_x
        and minimum_y <= y <= maximum_y
        and minimum_z <= z <= maximum_z
    )
