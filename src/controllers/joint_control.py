"""Joint-space PD and computed-torque control examples."""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from src.models.two_link_dynamics import (
    TwoLinkManipulatorDynamics,
)


@dataclass(frozen=True)
class JointControllerGains:
    kp_1: float = 90.0
    kp_2: float = 70.0
    kd_1: float = 20.0
    kd_2: float = 16.0

    @property
    def kp(self) -> np.ndarray:
        return np.diag(
            [self.kp_1, self.kp_2]
        )

    @property
    def kd(self) -> np.ndarray:
        return np.diag(
            [self.kd_1, self.kd_2]
        )


class JointSpacePD:
    def __init__(
        self,
        gains: JointControllerGains,
        gravity_compensation: bool = False,
        model: TwoLinkManipulatorDynamics | None = None,
    ) -> None:
        self.g = gains
        self.gravity_compensation = bool(
            gravity_compensation
        )
        self.model = model

        if (
            self.gravity_compensation
            and self.model is None
        ):
            raise ValueError(
                "model is required for gravity compensation"
            )

    def torque(
        self,
        q: np.ndarray,
        qdot: np.ndarray,
        q_desired: np.ndarray,
        qdot_desired: np.ndarray,
    ) -> np.ndarray:
        position_error = (
            np.asarray(q_desired, dtype=float)
            - np.asarray(q, dtype=float)
        )
        velocity_error = (
            np.asarray(qdot_desired, dtype=float)
            - np.asarray(qdot, dtype=float)
        )

        result = (
            self.g.kp@position_error
            + self.g.kd@velocity_error
        )

        if self.gravity_compensation:
            result = (
                result
                + self.model.gravity_vector(q)
            )

        return result


class ComputedTorqueController:
    def __init__(
        self,
        model: TwoLinkManipulatorDynamics,
        gains: JointControllerGains,
    ) -> None:
        self.model = model
        self.g = gains

    def torque(
        self,
        q: np.ndarray,
        qdot: np.ndarray,
        q_desired: np.ndarray,
        qdot_desired: np.ndarray,
        qddot_desired: np.ndarray,
    ) -> np.ndarray:
        q = np.asarray(q, dtype=float)
        qdot = np.asarray(qdot, dtype=float)
        q_desired = np.asarray(
            q_desired,
            dtype=float,
        )
        qdot_desired = np.asarray(
            qdot_desired,
            dtype=float,
        )
        qddot_desired = np.asarray(
            qddot_desired,
            dtype=float,
        )

        commanded_acceleration = (
            qddot_desired
            + self.g.kd@(qdot_desired-qdot)
            + self.g.kp@(q_desired-q)
        )

        return self.model.inverse_dynamics(
            q,
            qdot,
            commanded_acceleration,
            include_friction=True,
        )
