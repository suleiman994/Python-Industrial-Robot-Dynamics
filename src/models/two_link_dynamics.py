"""Analytical dynamics of a planar two-link industrial manipulator."""

from __future__ import annotations

from dataclasses import dataclass, replace
import numpy as np


@dataclass(frozen=True)
class TwoLinkParameters:
    link_1_length_m: float = 0.80
    link_2_length_m: float = 0.60
    link_1_com_m: float = 0.40
    link_2_com_m: float = 0.30
    link_1_mass_kg: float = 6.0
    link_2_mass_kg: float = 4.0
    link_1_inertia_kg_m2: float = 0.32
    link_2_inertia_kg_m2: float = 0.12
    gravity_mps2: float = 9.81
    viscous_friction_1_nms_rad: float = 0.20
    viscous_friction_2_nms_rad: float = 0.15
    coulomb_friction_1_nm: float = 0.12
    coulomb_friction_2_nm: float = 0.09
    friction_smoothing_rad_s: float = 0.03
    payload_mass_kg: float = 0.0

    def validate(self) -> None:
        positive = {
            "link_1_length_m": self.link_1_length_m,
            "link_2_length_m": self.link_2_length_m,
            "link_1_com_m": self.link_1_com_m,
            "link_2_com_m": self.link_2_com_m,
            "link_1_mass_kg": self.link_1_mass_kg,
            "link_2_mass_kg": self.link_2_mass_kg,
            "link_1_inertia_kg_m2": self.link_1_inertia_kg_m2,
            "link_2_inertia_kg_m2": self.link_2_inertia_kg_m2,
            "gravity_mps2": self.gravity_mps2,
            "friction_smoothing_rad_s": (
                self.friction_smoothing_rad_s
            ),
        }
        for name, value in positive.items():
            if value <= 0.0:
                raise ValueError(f"{name} must be positive")

        nonnegative = {
            "viscous_friction_1_nms_rad": (
                self.viscous_friction_1_nms_rad
            ),
            "viscous_friction_2_nms_rad": (
                self.viscous_friction_2_nms_rad
            ),
            "coulomb_friction_1_nm": (
                self.coulomb_friction_1_nm
            ),
            "coulomb_friction_2_nm": (
                self.coulomb_friction_2_nm
            ),
            "payload_mass_kg": self.payload_mass_kg,
        }
        for name, value in nonnegative.items():
            if value < 0.0:
                raise ValueError(
                    f"{name} must be nonnegative"
                )

        if self.link_1_com_m > self.link_1_length_m:
            raise ValueError("link 1 COM lies outside link")
        if self.link_2_com_m > self.link_2_length_m:
            raise ValueError("link 2 COM lies outside link")

    def with_payload(
        self,
        payload_mass_kg: float,
    ) -> "TwoLinkParameters":
        return replace(
            self,
            payload_mass_kg=float(payload_mass_kg),
        )


class TwoLinkManipulatorDynamics:
    """Model:
        M(q) q_ddot + C(q,q_dot) q_dot
        + g(q) + f(q_dot) = tau
    """

    def __init__(
        self,
        parameters: TwoLinkParameters,
    ) -> None:
        parameters.validate()
        self.p = parameters

    def _coupling_coefficient(self) -> float:
        p = self.p
        return (
            p.link_2_mass_kg
            * p.link_1_length_m
            * p.link_2_com_m
            + p.payload_mass_kg
            * p.link_1_length_m
            * p.link_2_length_m
        )

    def mass_matrix(
        self,
        joint_position_rad: np.ndarray,
    ) -> np.ndarray:
        q1, q2 = np.asarray(
            joint_position_rad,
            dtype=float,
        ).reshape(2)
        del q1

        p = self.p
        c2 = np.cos(q2)
        beta = self._coupling_coefficient()

        m11 = (
            p.link_1_inertia_kg_m2
            + p.link_2_inertia_kg_m2
            + p.link_1_mass_kg
            * p.link_1_com_m**2
            + p.link_2_mass_kg
            * (
                p.link_1_length_m**2
                + p.link_2_com_m**2
            )
            + p.payload_mass_kg
            * (
                p.link_1_length_m**2
                + p.link_2_length_m**2
            )
            + 2.0*beta*c2
        )
        m12 = (
            p.link_2_inertia_kg_m2
            + p.link_2_mass_kg
            * p.link_2_com_m**2
            + p.payload_mass_kg
            * p.link_2_length_m**2
            + beta*c2
        )
        m22 = (
            p.link_2_inertia_kg_m2
            + p.link_2_mass_kg
            * p.link_2_com_m**2
            + p.payload_mass_kg
            * p.link_2_length_m**2
        )

        return np.array(
            [
                [m11, m12],
                [m12, m22],
            ],
            dtype=float,
        )

    def mass_matrix_derivative(
        self,
        joint_position_rad: np.ndarray,
        joint_velocity_rad_s: np.ndarray,
    ) -> np.ndarray:
        q1, q2 = np.asarray(
            joint_position_rad,
            dtype=float,
        ).reshape(2)
        q1_dot, q2_dot = np.asarray(
            joint_velocity_rad_s,
            dtype=float,
        ).reshape(2)
        del q1, q1_dot

        beta = self._coupling_coefficient()
        derivative_q2 = np.array(
            [
                [
                    -2.0*beta*np.sin(q2),
                    -beta*np.sin(q2),
                ],
                [
                    -beta*np.sin(q2),
                    0.0,
                ],
            ],
            dtype=float,
        )
        return derivative_q2*q2_dot

    def coriolis_matrix(
        self,
        joint_position_rad: np.ndarray,
        joint_velocity_rad_s: np.ndarray,
    ) -> np.ndarray:
        q1, q2 = np.asarray(
            joint_position_rad,
            dtype=float,
        ).reshape(2)
        q1_dot, q2_dot = np.asarray(
            joint_velocity_rad_s,
            dtype=float,
        ).reshape(2)
        del q1

        h = (
            self._coupling_coefficient()
            * np.sin(q2)
        )

        return np.array(
            [
                [
                    -h*q2_dot,
                    -h*(q1_dot+q2_dot),
                ],
                [h*q1_dot, 0.0],
            ],
            dtype=float,
        )

    def coriolis_vector(
        self,
        joint_position_rad: np.ndarray,
        joint_velocity_rad_s: np.ndarray,
    ) -> np.ndarray:
        velocity = np.asarray(
            joint_velocity_rad_s,
            dtype=float,
        ).reshape(2)
        return self.coriolis_matrix(
            joint_position_rad,
            velocity,
        ) @ velocity

    def gravity_vector(
        self,
        joint_position_rad: np.ndarray,
    ) -> np.ndarray:
        q1, q2 = np.asarray(
            joint_position_rad,
            dtype=float,
        ).reshape(2)
        p = self.p
        gravity = p.gravity_mps2

        g1 = (
            (
                p.link_1_mass_kg*p.link_1_com_m
                + p.link_2_mass_kg*p.link_1_length_m
                + p.payload_mass_kg*p.link_1_length_m
            )
            * gravity*np.cos(q1)
            + (
                p.link_2_mass_kg*p.link_2_com_m
                + p.payload_mass_kg*p.link_2_length_m
            )
            * gravity*np.cos(q1+q2)
        )
        g2 = (
            (
                p.link_2_mass_kg*p.link_2_com_m
                + p.payload_mass_kg*p.link_2_length_m
            )
            * gravity*np.cos(q1+q2)
        )

        return np.array([g1, g2], dtype=float)

    def friction_vector(
        self,
        joint_velocity_rad_s: np.ndarray,
    ) -> np.ndarray:
        velocity = np.asarray(
            joint_velocity_rad_s,
            dtype=float,
        ).reshape(2)
        p = self.p

        viscous = np.array(
            [
                p.viscous_friction_1_nms_rad,
                p.viscous_friction_2_nms_rad,
            ],
            dtype=float,
        )*velocity

        coulomb = np.array(
            [
                p.coulomb_friction_1_nm,
                p.coulomb_friction_2_nm,
            ],
            dtype=float,
        )*np.tanh(
            velocity/p.friction_smoothing_rad_s
        )

        return viscous+coulomb

    def inverse_dynamics(
        self,
        joint_position_rad: np.ndarray,
        joint_velocity_rad_s: np.ndarray,
        joint_acceleration_rad_s2: np.ndarray,
        include_friction: bool = True,
    ) -> np.ndarray:
        q = np.asarray(
            joint_position_rad,
            dtype=float,
        ).reshape(2)
        qdot = np.asarray(
            joint_velocity_rad_s,
            dtype=float,
        ).reshape(2)
        qddot = np.asarray(
            joint_acceleration_rad_s2,
            dtype=float,
        ).reshape(2)

        torque = (
            self.mass_matrix(q)@qddot
            + self.coriolis_vector(q, qdot)
            + self.gravity_vector(q)
        )

        if include_friction:
            torque = (
                torque
                + self.friction_vector(qdot)
            )

        return torque

    def forward_dynamics(
        self,
        joint_position_rad: np.ndarray,
        joint_velocity_rad_s: np.ndarray,
        joint_torque_nm: np.ndarray,
        include_friction: bool = True,
    ) -> np.ndarray:
        q = np.asarray(
            joint_position_rad,
            dtype=float,
        ).reshape(2)
        qdot = np.asarray(
            joint_velocity_rad_s,
            dtype=float,
        ).reshape(2)
        torque = np.asarray(
            joint_torque_nm,
            dtype=float,
        ).reshape(2)

        right_hand_side = (
            torque
            - self.coriolis_vector(q, qdot)
            - self.gravity_vector(q)
        )

        if include_friction:
            right_hand_side = (
                right_hand_side
                - self.friction_vector(qdot)
            )

        return np.linalg.solve(
            self.mass_matrix(q),
            right_hand_side,
        )

    def state_derivative(
        self,
        state: np.ndarray,
        joint_torque_nm: np.ndarray,
        include_friction: bool = True,
    ) -> np.ndarray:
        state_array = np.asarray(
            state,
            dtype=float,
        ).reshape(4)
        q = state_array[:2]
        qdot = state_array[2:]

        qddot = self.forward_dynamics(
            q,
            qdot,
            joint_torque_nm,
            include_friction=include_friction,
        )

        return np.concatenate([qdot, qddot])

    def kinetic_energy(
        self,
        joint_position_rad: np.ndarray,
        joint_velocity_rad_s: np.ndarray,
    ) -> float:
        q = np.asarray(
            joint_position_rad,
            dtype=float,
        ).reshape(2)
        qdot = np.asarray(
            joint_velocity_rad_s,
            dtype=float,
        ).reshape(2)

        return float(
            0.5*qdot.T
            @ self.mass_matrix(q)
            @ qdot
        )

    def potential_energy(
        self,
        joint_position_rad: np.ndarray,
    ) -> float:
        q1, q2 = np.asarray(
            joint_position_rad,
            dtype=float,
        ).reshape(2)
        p = self.p
        gravity = p.gravity_mps2

        return float(
            (
                p.link_1_mass_kg*p.link_1_com_m
                + p.link_2_mass_kg*p.link_1_length_m
                + p.payload_mass_kg*p.link_1_length_m
            )
            * gravity*np.sin(q1)
            + (
                p.link_2_mass_kg*p.link_2_com_m
                + p.payload_mass_kg*p.link_2_length_m
            )
            * gravity*np.sin(q1+q2)
        )

    def total_energy(
        self,
        joint_position_rad: np.ndarray,
        joint_velocity_rad_s: np.ndarray,
    ) -> float:
        return (
            self.kinetic_energy(
                joint_position_rad,
                joint_velocity_rad_s,
            )
            + self.potential_energy(
                joint_position_rad
            )
        )

    def joint_positions(
        self,
        joint_position_rad: np.ndarray,
    ) -> np.ndarray:
        q1, q2 = np.asarray(
            joint_position_rad,
            dtype=float,
        ).reshape(2)
        p = self.p

        base = np.zeros(2)
        elbow = np.array(
            [
                p.link_1_length_m*np.cos(q1),
                p.link_1_length_m*np.sin(q1),
            ],
            dtype=float,
        )
        tip = elbow + np.array(
            [
                p.link_2_length_m*np.cos(q1+q2),
                p.link_2_length_m*np.sin(q1+q2),
            ],
            dtype=float,
        )

        return np.vstack([base, elbow, tip])

    def end_effector_position(
        self,
        joint_position_rad: np.ndarray,
    ) -> np.ndarray:
        return self.joint_positions(
            joint_position_rad
        )[-1]
