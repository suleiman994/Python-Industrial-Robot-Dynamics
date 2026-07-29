"""Tests for the two-link robot dynamics model."""

import numpy as np

from src.models.two_link_dynamics import (
    TwoLinkManipulatorDynamics,
    TwoLinkParameters,
)


def make_model() -> TwoLinkManipulatorDynamics:
    return TwoLinkManipulatorDynamics(
        TwoLinkParameters()
    )


def test_mass_matrix_is_symmetric_positive_definite() -> None:
    model = make_model()

    for q2 in np.linspace(-np.pi, np.pi, 80):
        M = model.mass_matrix(
            np.array([0.4, q2])
        )
        assert np.allclose(
            M,
            M.T,
            atol=1e-12,
        )
        assert np.all(
            np.linalg.eigvalsh(M) > 0.0
        )


def test_inverse_and_forward_dynamics_are_consistent() -> None:
    model = make_model()
    q = np.array([0.45, -0.75])
    qdot = np.array([0.8, -0.35])
    qddot = np.array([1.4, -0.9])

    torque = model.inverse_dynamics(
        q,
        qdot,
        qddot,
        include_friction=True,
    )
    reconstructed = model.forward_dynamics(
        q,
        qdot,
        torque,
        include_friction=True,
    )

    assert np.allclose(
        reconstructed,
        qddot,
        atol=1e-11,
    )


def test_gravity_compensation_gives_zero_acceleration() -> None:
    model = make_model()
    q = np.array([0.6, -0.5])
    qdot = np.zeros(2)
    torque = model.gravity_vector(q)

    acceleration = model.forward_dynamics(
        q,
        qdot,
        torque,
        include_friction=False,
    )

    assert np.allclose(
        acceleration,
        np.zeros(2),
        atol=1e-12,
    )


def test_mdot_minus_2c_is_skew_symmetric() -> None:
    model = make_model()
    q = np.array([0.35, 0.70])
    qdot = np.array([0.9, -0.45])

    matrix = (
        model.mass_matrix_derivative(
            q,
            qdot,
        )
        - 2.0*model.coriolis_matrix(
            q,
            qdot,
        )
    )

    assert np.allclose(
        matrix+matrix.T,
        np.zeros((2, 2)),
        atol=1e-12,
    )
