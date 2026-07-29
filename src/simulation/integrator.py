"""Numerical integration tools for robot dynamics."""

from __future__ import annotations

from collections.abc import Callable
import numpy as np

from src.models.two_link_dynamics import (
    TwoLinkManipulatorDynamics,
)


TorqueFunction = Callable[
    [float, np.ndarray],
    np.ndarray,
]


def rk4_step(
    model: TwoLinkManipulatorDynamics,
    time_s: float,
    state: np.ndarray,
    torque_function: TorqueFunction,
    time_step_s: float,
    include_friction: bool,
) -> np.ndarray:
    dt = float(time_step_s)
    x = np.asarray(state, dtype=float)

    def derivative(
        evaluation_time: float,
        evaluation_state: np.ndarray,
    ) -> np.ndarray:
        torque = torque_function(
            evaluation_time,
            evaluation_state,
        )
        return model.state_derivative(
            evaluation_state,
            torque,
            include_friction=include_friction,
        )

    k1 = derivative(time_s, x)
    k2 = derivative(
        time_s+0.5*dt,
        x+0.5*dt*k1,
    )
    k3 = derivative(
        time_s+0.5*dt,
        x+0.5*dt*k2,
    )
    k4 = derivative(
        time_s+dt,
        x+dt*k3,
    )

    return x + dt*(
        k1+2.0*k2+2.0*k3+k4
    )/6.0


def simulate(
    model: TwoLinkManipulatorDynamics,
    initial_state: np.ndarray,
    torque_function: TorqueFunction,
    final_time_s: float,
    time_step_s: float = 0.002,
    include_friction: bool = True,
) -> dict:
    dt = float(time_step_s)
    time = np.arange(
        0.0,
        float(final_time_s)+0.5*dt,
        dt,
    )

    state = np.zeros(
        (len(time), 4),
        dtype=float,
    )
    state[0] = np.asarray(
        initial_state,
        dtype=float,
    ).reshape(4)

    torque = np.zeros(
        (len(time), 2),
        dtype=float,
    )
    acceleration = np.zeros(
        (len(time), 2),
        dtype=float,
    )
    kinetic = np.zeros(len(time))
    potential = np.zeros(len(time))
    total = np.zeros(len(time))
    end_effector = np.zeros(
        (len(time), 2),
        dtype=float,
    )

    for index, current_time in enumerate(time):
        torque[index] = torque_function(
            current_time,
            state[index],
        )
        acceleration[index] = (
            model.forward_dynamics(
                state[index, :2],
                state[index, 2:],
                torque[index],
                include_friction=include_friction,
            )
        )
        kinetic[index] = model.kinetic_energy(
            state[index, :2],
            state[index, 2:],
        )
        potential[index] = model.potential_energy(
            state[index, :2]
        )
        total[index] = kinetic[index]+potential[index]
        end_effector[index] = (
            model.end_effector_position(
                state[index, :2]
            )
        )

        if index < len(time)-1:
            state[index+1] = rk4_step(
                model,
                current_time,
                state[index],
                torque_function,
                dt,
                include_friction,
            )

    return {
        "time_s": time,
        "state": state,
        "joint_position_rad": state[:, :2],
        "joint_velocity_rad_s": state[:, 2:],
        "joint_acceleration_rad_s2": acceleration,
        "joint_torque_nm": torque,
        "kinetic_energy_j": kinetic,
        "potential_energy_j": potential,
        "total_energy_j": total,
        "end_effector_xy_m": end_effector,
    }
