"""Проверки распознавания грузов в окружении ROS, без запуска Gazebo."""

import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from object_detector import ObjectDetector, cluster_points, get_object_position


class CargoDetectionTest(unittest.TestCase):
    def detect(self, frame):
        detector = ObjectDetector.__new__(ObjectDetector)
        detector.min_contour_area = 1200
        return [label for label, _, _ in detector._detect_cargos(frame, frame.copy())]

    def test_slanted_prism_and_cube_of_same_color(self):
        frame = np.zeros((320, 480, 3), np.uint8)
        # При наклонном обзоре у силуэта призмы видно четыре вершины.
        prism = np.array([[60, 200], [105, 90], [132, 90], [186, 200]])
        cv2.fillConvexPoly(frame, prism, (0, 102, 0))
        cv2.rectangle(frame, (250, 80), (355, 230), (0, 102, 0), -1)
        cv2.rectangle(frame, (250, 80), (355, 185), (0, 255, 0), -1)
        self.assertCountEqual(self.detect(frame), ["cargo:green_triangle", "cargo:green_square"])

    def test_cylinder_and_clipped_object(self):
        frame = np.zeros((320, 480, 3), np.uint8)
        cv2.circle(frame, (240, 160), 58, (0, 255, 255), -1)
        cv2.rectangle(frame, (0, 100), (95, 205), (0, 0, 255), -1)
        self.assertEqual(self.detect(frame), ["cargo:yellow_circle"])

    def test_shape_votes_do_not_mix_colors_or_qr_codes(self):
        labels = ["cargo:green_triangle"] * 3 + ["cargo:green_square"] * 2
        labels += ["cargo:red_square"] * 3 + ["qr:CNT-1000"] * 3 + ["qr:CNT-1001"] * 3
        result = cluster_points([(1.0, 2.0)] * len(labels), labels, 0.4, 3)
        self.assertCountEqual([label for label, _ in result],
                              ["cargo:green_triangle", "cargo:red_square", "qr:CNT-1000", "qr:CNT-1001"])

    def test_two_identical_cubes_in_one_frame(self):
        detections = [(0.5, "cargo:green_square", u, 0) for u in (0, 1)]
        telemetry = [(t, 0, 0, 1.25, 0, 0, 0) for t in (0, 1)]
        points = get_object_position(
            {"cargo": 0.2, "square": 0.25}, 0.4, 1, detections, telemetry,
            np.eye(3), np.zeros(5), np.diag([1, -1, -1]), np.zeros(3),
        )
        np.testing.assert_allclose([xy for _, xy in points], [[0, 0], [1, 0]])


if __name__ == "__main__":
    unittest.main()
