"""Metrics for industrial-robot dynamics experiments."""

from __future__ import annotations

import numpy as np


def rmse(
    first: np.ndarray,
    second: np.ndarray,
) -> float:
    error = (
        np.asarray(first, dtype=float)
        - np.asarray(second, dtype=float)
    )
    return float(
        np.sqrt(np.mean(error*error))
    )


def maximum_vector_norm(
    vectors: np.ndarray,
) -> float:
    values = np.asarray(vectors, dtype=float)
    return float(
        np.max(
            np.linalg.norm(values, axis=1)
        )
    )


def energy_drift_percent(
    energy_j: np.ndarray,
) -> float:
    energy = np.asarray(
        energy_j,
        dtype=float,
    )
    reference = max(
        abs(float(energy[0])),
        1e-12,
    )
    return float(
        100.0
        * np.max(
            np.abs(energy-energy[0])
        )
        / reference
    )


def settling_time(
    time_s: np.ndarray,
    error: np.ndarray,
    tolerance_rad: float,
) -> float:
    time = np.asarray(time_s, dtype=float)
    error_array = np.asarray(
        error,
        dtype=float,
    )
    norm = np.linalg.norm(
        error_array,
        axis=1,
    )

    inside = norm <= float(tolerance_rad)
    for index in range(len(time)):
        if np.all(inside[index:]):
            return float(time[index])

    return float("nan")
