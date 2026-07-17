#!/usr/bin/env python3
"""Generate deterministic, physically consistent planar calibration views."""

import argparse
import pathlib

import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--rows", type=int, default=6, help="inner corner rows")
    parser.add_argument("--cols", type=int, default=9, help="inner corner columns")
    parser.add_argument("--count", type=int, default=16)
    parser.add_argument("--square-size", type=float, default=0.025)
    args = parser.parse_args()
    output = pathlib.Path(args.output)
    output.mkdir(parents=True, exist_ok=True)

    pixels_per_square = 80
    board_rows = args.rows + 1
    board_cols = args.cols + 1
    board = np.zeros(
        (board_rows * pixels_per_square, board_cols * pixels_per_square), np.uint8)
    for row in range(board_rows):
        for column in range(board_cols):
            if (row + column) % 2:
                board[
                    row * pixels_per_square:(row + 1) * pixels_per_square,
                    column * pixels_per_square:(column + 1) * pixels_per_square] = 255
    board = cv2.cvtColor(board, cv2.COLOR_GRAY2BGR)

    image_width, image_height = 640, 480
    camera_matrix = np.array(
        [[520.0, 0.0, 319.5], [0.0, 515.0, 239.5], [0.0, 0.0, 1.0]], np.float64)
    source = np.float32([
        [0, 0], [board.shape[1] - 1, 0],
        [board.shape[1] - 1, board.shape[0] - 1], [0, board.shape[0] - 1]])
    width_m = board_cols * args.square_size
    height_m = board_rows * args.square_size
    outer_corners = np.float32([
        [-width_m / 2, -height_m / 2, 0],
        [width_m / 2, -height_m / 2, 0],
        [width_m / 2, height_m / 2, 0],
        [-width_m / 2, height_m / 2, 0]])
    rng = np.random.default_rng(42)
    written = 0
    attempts = 0
    while written < args.count and attempts < args.count * 10:
        attempts += 1
        rotation = rng.uniform([-0.42, -0.48, -0.25], [0.42, 0.48, 0.25]).astype(np.float64)
        translation = np.array([
            rng.uniform(-0.13, 0.13), rng.uniform(-0.09, 0.09), rng.uniform(0.55, 0.95)],
            np.float64)
        projected, _ = cv2.projectPoints(
            outer_corners, rotation, translation, camera_matrix, np.zeros(5))
        destination = projected.reshape(-1, 2).astype(np.float32)
        if (destination[:, 0].min() < 15 or destination[:, 0].max() >= image_width - 15 or
                destination[:, 1].min() < 15 or destination[:, 1].max() >= image_height - 15):
            continue
        transform = cv2.getPerspectiveTransform(source, destination)
        image = cv2.warpPerspective(
            board, transform, (image_width, image_height),
            flags=cv2.INTER_LINEAR, borderValue=(180, 180, 180))
        image = cv2.GaussianBlur(image, (3, 3), 0.35)
        path = output / f"board_{written:02d}.png"
        if not cv2.imwrite(str(path), image):
            raise RuntimeError(f"cannot write {path}")
        written += 1
    if written != args.count:
        raise RuntimeError(f"generated only {written}/{args.count} valid views")
    print(f"generated={written} seed=42 synthetic=true output={output}")


if __name__ == "__main__":
    main()
