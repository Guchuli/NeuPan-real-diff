"""Path preprocessing helpers for NeuPAN's reference path."""

from typing import Optional

import numpy as np


def resample_path(
    positions: np.ndarray,
    spacing: float,
    headings: Optional[np.ndarray] = None,
    heading_smoothing_distance: float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Resample a polyline uniformly by arc length and smooth its headings."""
    positions = np.asarray(positions, dtype=float)
    if positions.ndim != 2 or positions.shape[1] != 2 or positions.shape[0] == 0:
        raise ValueError("positions must be a non-empty Nx2 array")
    if not np.all(np.isfinite(positions)):
        raise ValueError("positions must contain only finite values")
    if not np.isfinite(spacing) or spacing <= 0.0:
        raise ValueError("spacing must be greater than zero")
    if (
        not np.isfinite(heading_smoothing_distance)
        or heading_smoothing_distance < 0.0
    ):
        raise ValueError("heading_smoothing_distance cannot be negative")

    if headings is not None:
        headings = np.asarray(headings, dtype=float).reshape(-1)
        if headings.shape[0] != positions.shape[0]:
            raise ValueError("headings must have one value per position")
        if not np.all(np.isfinite(headings)):
            raise ValueError("headings must contain only finite values")

    kept_positions = [positions[0]]
    kept_headings = [headings[0]] if headings is not None else None
    for index in range(1, positions.shape[0]):
        if np.linalg.norm(positions[index] - kept_positions[-1]) <= 1e-9:
            if kept_headings is not None:
                kept_headings[-1] = headings[index]
            continue
        kept_positions.append(positions[index])
        if kept_headings is not None:
            kept_headings.append(headings[index])

    positions = np.asarray(kept_positions)
    headings = (
        np.asarray(kept_headings) if kept_headings is not None else None
    )
    if positions.shape[0] == 1:
        single_heading = 0.0 if headings is None else headings[0]
        return positions, np.array([single_heading], dtype=float)

    segment_lengths = np.linalg.norm(np.diff(positions, axis=0), axis=1)
    arc_lengths = np.concatenate(([0.0], np.cumsum(segment_lengths)))
    total_length = arc_lengths[-1]

    sample_distances = np.arange(0.0, total_length, spacing)
    if sample_distances.size == 0:
        sample_distances = np.array([0.0])
    if total_length - sample_distances[-1] > 1e-9:
        sample_distances = np.append(sample_distances, total_length)
    else:
        sample_distances[-1] = total_length

    resampled_positions = np.column_stack([
        np.interp(sample_distances, arc_lengths, positions[:, axis])
        for axis in range(2)
    ])

    if headings is None:
        half_window = max(heading_smoothing_distance / 2.0, spacing / 2.0)
        start_distances = np.maximum(0.0, sample_distances - half_window)
        end_distances = np.minimum(total_length, sample_distances + half_window)
        start_points = np.column_stack([
            np.interp(start_distances, arc_lengths, positions[:, axis])
            for axis in range(2)
        ])
        end_points = np.column_stack([
            np.interp(end_distances, arc_lengths, positions[:, axis])
            for axis in range(2)
        ])
        tangent = end_points - start_points
        resampled_headings = np.arctan2(tangent[:, 1], tangent[:, 0])
    else:
        unwrapped_headings = np.unwrap(headings)
        interpolated = np.interp(
            sample_distances, arc_lengths, unwrapped_headings
        )
        if heading_smoothing_distance == 0.0:
            resampled_headings = interpolated
        else:
            half_window = heading_smoothing_distance / 2.0
            smoothed = np.empty_like(interpolated)
            for index, distance in enumerate(sample_distances):
                mask = (
                    np.abs(sample_distances - distance) <= half_window + 1e-9
                )
                sin_mean = np.mean(np.sin(interpolated[mask]))
                cos_mean = np.mean(np.cos(interpolated[mask]))
                if np.hypot(sin_mean, cos_mean) <= 1e-9:
                    smoothed[index] = interpolated[index]
                else:
                    smoothed[index] = np.arctan2(sin_mean, cos_mean)
            resampled_headings = smoothed

    resampled_headings = np.arctan2(
        np.sin(resampled_headings), np.cos(resampled_headings)
    )
    return resampled_positions, resampled_headings
