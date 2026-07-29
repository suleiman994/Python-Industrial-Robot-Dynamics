"""Robotics Series Phase 5: dynamics of industrial robots."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
import numpy as np
import pandas as pd

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from src.analysis.metrics import (
    energy_drift_percent,
    maximum_vector_norm,
    rmse,
    settling_time,
)
from src.controllers.joint_control import (
    ComputedTorqueController,
    JointControllerGains,
    JointSpacePD,
)
from src.models.two_link_dynamics import (
    TwoLinkManipulatorDynamics,
    TwoLinkParameters,
)
from src.simulation.integrator import simulate

FIGURES = PROJECT_ROOT / "results" / "figures"
ANIMATIONS = PROJECT_ROOT / "results" / "animations"
METRICS = PROJECT_ROOT / "results" / "metrics"


def save_dynamics_structure_diagram() -> None:
    fig, ax = plt.subplots(figsize=(12.0, 6.5))
    ax.set_xlim(0.0, 12.0)
    ax.set_ylim(0.0, 7.0)
    ax.axis("off")

    blocks = [
        (0.4, 2.7, 2.1, 1.0, "Joint torque\nτ"),
        (3.1, 4.8, 2.5, 1.0, "Inertia\nM(q)q̈"),
        (3.1, 3.2, 2.5, 1.0, "Coriolis / centrifugal\nC(q,q̇)q̇"),
        (3.1, 1.6, 2.5, 1.0, "Gravity\ng(q)"),
        (6.3, 1.6, 2.5, 1.0, "Friction\nf(q̇)"),
        (9.4, 2.7, 2.1, 1.0, "Robot motion\nq, q̇, q̈"),
    ]

    for x, y, w, h, text in blocks:
        ax.add_patch(
            FancyBboxPatch(
                (x, y),
                w,
                h,
                boxstyle="round,pad=0.05",
                fill=False,
                linewidth=2.0,
            )
        )
        ax.text(
            x+w/2,
            y+h/2,
            text,
            ha="center",
            va="center",
            fontsize=10,
        )

    for start, end in [
        ((2.5, 3.2), (3.1, 5.3)),
        ((2.5, 3.2), (3.1, 3.7)),
        ((2.5, 3.2), (3.1, 2.1)),
        ((2.5, 3.2), (6.3, 2.1)),
        ((5.6, 5.3), (9.4, 3.2)),
        ((5.6, 3.7), (9.4, 3.2)),
        ((5.6, 2.1), (9.4, 3.2)),
        ((8.8, 2.1), (9.4, 3.2)),
    ]:
        ax.add_patch(
            FancyArrowPatch(
                start,
                end,
                arrowstyle="->",
                mutation_scale=15,
                linewidth=1.2,
                connectionstyle="arc3,rad=0.05",
            )
        )

    ax.text(
        6.0,
        6.3,
        "M(q)q̈ + C(q,q̇)q̇ + g(q) + f(q̇) = τ",
        ha="center",
        fontsize=17,
    )
    ax.text(
        6.0,
        0.5,
        (
            "Robot dynamics explains how torque, inertia, gravity, "
            "velocity coupling, friction, and payload create motion."
        ),
        ha="center",
        fontsize=11,
    )

    fig.tight_layout()
    fig.savefig(
        FIGURES / "01_robot_dynamics_structure.png",
        dpi=190,
    )
    plt.close(fig)


def save_mass_matrix_sweep(
    model: TwoLinkManipulatorDynamics,
) -> pd.DataFrame:
    q2_values = np.linspace(
        -np.pi,
        np.pi,
        600,
    )

    rows = []
    for q2 in q2_values:
        M = model.mass_matrix(
            np.array([0.0, q2])
        )
        eigenvalues = np.linalg.eigvalsh(M)
        rows.append({
            "q2_rad": q2,
            "q2_deg": np.rad2deg(q2),
            "M11": M[0, 0],
            "M12": M[0, 1],
            "M22": M[1, 1],
            "eigenvalue_min": eigenvalues[0],
            "eigenvalue_max": eigenvalues[1],
            "condition_number": np.linalg.cond(M),
            "determinant": np.linalg.det(M),
        })

    table = pd.DataFrame(rows)

    fig, ax = plt.subplots(figsize=(10.7, 5.9))
    ax.plot(
        table["q2_deg"],
        table["M11"],
        linewidth=2.0,
        label="M11",
    )
    ax.plot(
        table["q2_deg"],
        table["M12"],
        linewidth=2.0,
        label="M12 = M21",
    )
    ax.plot(
        table["q2_deg"],
        table["M22"],
        linewidth=2.0,
        label="M22",
    )
    ax.set_title("Configuration-Dependent Mass Matrix")
    ax.set_xlabel("q2 [deg]")
    ax.set_ylabel("Inertia term")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "02_mass_matrix_elements.png",
        dpi=190,
    )
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10.7, 5.9))
    ax.plot(
        table["q2_deg"],
        table["eigenvalue_min"],
        linewidth=2.0,
        label="Minimum eigenvalue",
    )
    ax.plot(
        table["q2_deg"],
        table["eigenvalue_max"],
        linewidth=2.0,
        label="Maximum eigenvalue",
    )
    ax.set_title(
        "Mass Matrix Positive Definiteness"
    )
    ax.set_xlabel("q2 [deg]")
    ax.set_ylabel("Eigenvalue")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "03_mass_matrix_eigenvalues.png",
        dpi=190,
    )
    plt.close(fig)

    return table


def save_gravity_torque_map(
    model: TwoLinkManipulatorDynamics,
) -> pd.DataFrame:
    q1_values = np.linspace(
        -np.pi,
        np.pi,
        180,
    )
    q2_values = np.linspace(
        -np.pi,
        np.pi,
        180,
    )
    Q1, Q2 = np.meshgrid(
        q1_values,
        q2_values,
        indexing="xy",
    )

    tau_1 = np.zeros_like(Q1)
    tau_2 = np.zeros_like(Q1)

    for row in range(Q1.shape[0]):
        for col in range(Q1.shape[1]):
            gravity = model.gravity_vector(
                np.array(
                    [Q1[row, col], Q2[row, col]]
                )
            )
            tau_1[row, col] = gravity[0]
            tau_2[row, col] = gravity[1]

    fig, axes = plt.subplots(
        1,
        2,
        figsize=(13.0, 5.6),
    )

    for ax, values, title in [
        (axes[0], tau_1, "Joint 1 gravity torque"),
        (axes[1], tau_2, "Joint 2 gravity torque"),
    ]:
        image = ax.imshow(
            values,
            origin="lower",
            extent=[
                -180.0,
                180.0,
                -180.0,
                180.0,
            ],
            aspect="auto",
        )
        fig.colorbar(
            image,
            ax=ax,
            label="Torque [N·m]",
        )
        ax.set_title(title)
        ax.set_xlabel("q1 [deg]")
        ax.set_ylabel("q2 [deg]")

    fig.suptitle(
        "Gravity Torque Depends on Robot Configuration"
    )
    fig.tight_layout()
    fig.savefig(
        FIGURES / "04_gravity_torque_maps.png",
        dpi=190,
    )
    plt.close(fig)

    sample_indices = np.linspace(
        0,
        Q1.size-1,
        3500,
        dtype=int,
    )
    return pd.DataFrame({
        "q1_rad": Q1.ravel()[sample_indices],
        "q2_rad": Q2.ravel()[sample_indices],
        "gravity_tau_1_nm": (
            tau_1.ravel()[sample_indices]
        ),
        "gravity_tau_2_nm": (
            tau_2.ravel()[sample_indices]
        ),
    })


def save_coriolis_speed_sweep(
    model: TwoLinkManipulatorDynamics,
) -> pd.DataFrame:
    speed = np.linspace(
        -3.0,
        3.0,
        500,
    )
    q = np.deg2rad([35.0, 70.0])

    rows = []
    for value in speed:
        qdot = np.array(
            [value, -0.65*value]
        )
        coriolis = model.coriolis_vector(
            q,
            qdot,
        )
        rows.append({
            "speed_parameter_rad_s": value,
            "q1_dot_rad_s": qdot[0],
            "q2_dot_rad_s": qdot[1],
            "coriolis_tau_1_nm": coriolis[0],
            "coriolis_tau_2_nm": coriolis[1],
        })

    table = pd.DataFrame(rows)

    fig, ax = plt.subplots(figsize=(10.7, 5.9))
    ax.plot(
        table["speed_parameter_rad_s"],
        table["coriolis_tau_1_nm"],
        linewidth=2.0,
        label="Coriolis/centrifugal torque 1",
    )
    ax.plot(
        table["speed_parameter_rad_s"],
        table["coriolis_tau_2_nm"],
        linewidth=2.0,
        label="Coriolis/centrifugal torque 2",
    )
    ax.set_title(
        "Velocity Coupling Grows Nonlinearly with Joint Speed"
    )
    ax.set_xlabel("Speed parameter [rad/s]")
    ax.set_ylabel("Torque [N·m]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "05_coriolis_velocity_coupling.png",
        dpi=190,
    )
    plt.close(fig)

    return table


def inverse_forward_validation(
    model: TwoLinkManipulatorDynamics,
) -> pd.DataFrame:
    rng = np.random.default_rng(12)
    rows = []

    for sample in range(600):
        q = rng.uniform(
            low=np.deg2rad([-160.0, -145.0]),
            high=np.deg2rad([160.0, 145.0]),
        )
        qdot = rng.uniform(
            low=-2.5,
            high=2.5,
            size=2,
        )
        qddot = rng.uniform(
            low=-4.0,
            high=4.0,
            size=2,
        )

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
        error = reconstructed-qddot

        rows.append({
            "sample": sample,
            "q1_rad": q[0],
            "q2_rad": q[1],
            "q1_dot_rad_s": qdot[0],
            "q2_dot_rad_s": qdot[1],
            "q1_ddot_target_rad_s2": qddot[0],
            "q2_ddot_target_rad_s2": qddot[1],
            "tau_1_nm": torque[0],
            "tau_2_nm": torque[1],
            "q1_ddot_reconstructed_rad_s2": (
                reconstructed[0]
            ),
            "q2_ddot_reconstructed_rad_s2": (
                reconstructed[1]
            ),
            "acceleration_error_norm_rad_s2": float(
                np.linalg.norm(error)
            ),
        })

    table = pd.DataFrame(rows)

    fig, ax = plt.subplots(figsize=(9.5, 5.8))
    ax.hist(
        table[
            "acceleration_error_norm_rad_s2"
        ],
        bins=45,
    )
    ax.set_title(
        "Inverse-Dynamics and Forward-Dynamics Consistency"
    )
    ax.set_xlabel("Acceleration reconstruction error [rad/s²]")
    ax.set_ylabel("Count")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(
        FIGURES / "06_inverse_forward_dynamics_validation.png",
        dpi=190,
    )
    plt.close(fig)

    return table


def simulate_energy_cases(
    frictionless_model: TwoLinkManipulatorDynamics,
    friction_model: TwoLinkManipulatorDynamics,
) -> tuple[dict, dict]:
    initial_state = np.array(
        [
            np.deg2rad(55.0),
            np.deg2rad(-35.0),
            0.0,
            0.0,
        ],
        dtype=float,
    )

    zero_torque = lambda _time, _state: np.zeros(2)

    frictionless = simulate(
        frictionless_model,
        initial_state,
        zero_torque,
        final_time_s=7.0,
        time_step_s=0.002,
        include_friction=False,
    )
    damped = simulate(
        friction_model,
        initial_state,
        zero_torque,
        final_time_s=7.0,
        time_step_s=0.002,
        include_friction=True,
    )

    fig, ax = plt.subplots(figsize=(10.8, 6.0))
    ax.plot(
        frictionless["time_s"],
        frictionless["kinetic_energy_j"],
        linewidth=1.7,
        label="Kinetic energy",
    )
    ax.plot(
        frictionless["time_s"],
        frictionless["potential_energy_j"],
        linewidth=1.7,
        label="Potential energy",
    )
    ax.plot(
        frictionless["time_s"],
        frictionless["total_energy_j"],
        linewidth=2.2,
        label="Total energy",
    )
    ax.set_title(
        "Frictionless Free Motion: Energy Exchange and Conservation"
    )
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Energy [J]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "07_frictionless_energy_conservation.png",
        dpi=190,
    )
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10.8, 6.0))
    ax.plot(
        frictionless["time_s"],
        frictionless["total_energy_j"],
        linewidth=2.0,
        label="No friction",
    )
    ax.plot(
        damped["time_s"],
        damped["total_energy_j"],
        linewidth=2.0,
        label="With friction",
    )
    ax.set_title(
        "Friction Dissipates Mechanical Energy"
    )
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Total mechanical energy [J]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "08_friction_energy_dissipation.png",
        dpi=190,
    )
    plt.close(fig)

    return frictionless, damped


def simulate_step_torque(
    model: TwoLinkManipulatorDynamics,
) -> dict:
    initial_state = np.array(
        [
            np.deg2rad(20.0),
            np.deg2rad(-40.0),
            0.0,
            0.0,
        ]
    )

    def torque_function(
        time_s: float,
        state: np.ndarray,
    ) -> np.ndarray:
        del state
        applied = (
            np.array([18.0, 7.0])
            if 0.6 <= time_s < 1.6
            else np.zeros(2)
        )
        return applied

    result = simulate(
        model,
        initial_state,
        torque_function,
        final_time_s=5.0,
        time_step_s=0.002,
        include_friction=True,
    )

    fig, axes = plt.subplots(
        2,
        1,
        figsize=(10.8, 7.5),
        sharex=True,
    )
    axes[0].plot(
        result["time_s"],
        np.rad2deg(
            result["joint_position_rad"][:, 0]
        ),
        linewidth=2.0,
        label="q1",
    )
    axes[0].plot(
        result["time_s"],
        np.rad2deg(
            result["joint_position_rad"][:, 1]
        ),
        linewidth=2.0,
        label="q2",
    )
    axes[0].set_ylabel("Joint position [deg]")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend()

    axes[1].plot(
        result["time_s"],
        result["joint_torque_nm"][:, 0],
        linewidth=2.0,
        label="tau 1",
    )
    axes[1].plot(
        result["time_s"],
        result["joint_torque_nm"][:, 1],
        linewidth=2.0,
        label="tau 2",
    )
    axes[1].set_xlabel("Time [s]")
    axes[1].set_ylabel("Torque [N·m]")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend()

    fig.suptitle(
        "Nonlinear Joint Response to an Applied Torque Pulse"
    )
    fig.tight_layout()
    fig.savefig(
        FIGURES / "09_torque_pulse_response.png",
        dpi=190,
    )
    plt.close(fig)

    return result


def gravity_compensation_experiment(
    model: TwoLinkManipulatorDynamics,
) -> pd.DataFrame:
    q = np.deg2rad([30.0, -55.0])
    qdot = np.zeros(2)

    cases = {
        "zero_torque": np.zeros(2),
        "exact_gravity_compensation": (
            model.gravity_vector(q)
        ),
        "under_compensation_80_percent": (
            0.8*model.gravity_vector(q)
        ),
        "over_compensation_120_percent": (
            1.2*model.gravity_vector(q)
        ),
    }

    rows = []
    for name, torque in cases.items():
        acceleration = model.forward_dynamics(
            q,
            qdot,
            torque,
            include_friction=False,
        )
        rows.append({
            "case": name,
            "tau_1_nm": torque[0],
            "tau_2_nm": torque[1],
            "q1_ddot_rad_s2": acceleration[0],
            "q2_ddot_rad_s2": acceleration[1],
            "acceleration_norm_rad_s2": float(
                np.linalg.norm(acceleration)
            ),
        })

    table = pd.DataFrame(rows)

    fig, ax = plt.subplots(figsize=(10.0, 5.8))
    x = np.arange(len(table))
    width = 0.34
    ax.bar(
        x-width/2,
        table["q1_ddot_rad_s2"],
        width,
        label="q1 acceleration",
    )
    ax.bar(
        x+width/2,
        table["q2_ddot_rad_s2"],
        width,
        label="q2 acceleration",
    )
    ax.set_xticks(x)
    ax.set_xticklabels(
        [
            "Zero",
            "Exact",
            "80%",
            "120%",
        ]
    )
    ax.set_title(
        "Gravity Compensation Cancels Static Acceleration"
    )
    ax.set_ylabel("Acceleration [rad/s²]")
    ax.grid(True, axis="y", alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "10_gravity_compensation.png",
        dpi=190,
    )
    plt.close(fig)

    return table


def payload_experiment(
    base_parameters: TwoLinkParameters,
) -> pd.DataFrame:
    payloads = np.linspace(0.0, 8.0, 41)
    q = np.deg2rad([25.0, -35.0])
    qdot = np.array([0.7, -0.45])
    qddot = np.array([1.2, -0.8])

    rows = []
    for payload in payloads:
        model = TwoLinkManipulatorDynamics(
            base_parameters.with_payload(payload)
        )
        torque = model.inverse_dynamics(
            q,
            qdot,
            qddot,
            include_friction=True,
        )
        gravity = model.gravity_vector(q)
        M = model.mass_matrix(q)

        rows.append({
            "payload_mass_kg": payload,
            "tau_1_nm": torque[0],
            "tau_2_nm": torque[1],
            "gravity_tau_1_nm": gravity[0],
            "gravity_tau_2_nm": gravity[1],
            "mass_matrix_condition_number": (
                np.linalg.cond(M)
            ),
        })

    table = pd.DataFrame(rows)

    fig, ax = plt.subplots(figsize=(10.5, 5.9))
    ax.plot(
        table["payload_mass_kg"],
        table["tau_1_nm"],
        linewidth=2.0,
        label="Required joint 1 torque",
    )
    ax.plot(
        table["payload_mass_kg"],
        table["tau_2_nm"],
        linewidth=2.0,
        label="Required joint 2 torque",
    )
    ax.set_title(
        "Payload Increases Required Joint Torque"
    )
    ax.set_xlabel("Payload mass [kg]")
    ax.set_ylabel("Inverse-dynamics torque [N·m]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "11_payload_torque_effect.png",
        dpi=190,
    )
    plt.close(fig)

    return table


def desired_joint_trajectory(
    time_s: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    t = float(time_s)

    q = np.array(
        [
            0.55*np.sin(0.8*t),
            -0.40+0.45*np.sin(1.0*t+0.5),
        ]
    )
    qdot = np.array(
        [
            0.55*0.8*np.cos(0.8*t),
            0.45*1.0*np.cos(1.0*t+0.5),
        ]
    )
    qddot = np.array(
        [
            -0.55*0.8**2*np.sin(0.8*t),
            -0.45*1.0**2*np.sin(1.0*t+0.5),
        ]
    )
    return q, qdot, qddot


def controller_comparison(
    model: TwoLinkManipulatorDynamics,
) -> tuple[pd.DataFrame, dict]:
    gains = JointControllerGains()
    pd_controller = JointSpacePD(
        gains,
        gravity_compensation=False,
        model=None,
    )
    pd_gravity_controller = JointSpacePD(
        gains,
        gravity_compensation=True,
        model=model,
    )
    computed_torque = ComputedTorqueController(
        model,
        gains,
    )

    controllers = {}

    def make_torque_function(name: str):
        def torque_function(
            time_s: float,
            state: np.ndarray,
        ) -> np.ndarray:
            q = state[:2]
            qdot = state[2:]
            qd, qd_dot, qd_ddot = (
                desired_joint_trajectory(time_s)
            )

            if name == "PD":
                return pd_controller.torque(
                    q,
                    qdot,
                    qd,
                    qd_dot,
                )
            if name == "PD_plus_gravity":
                return pd_gravity_controller.torque(
                    q,
                    qdot,
                    qd,
                    qd_dot,
                )
            return computed_torque.torque(
                q,
                qdot,
                qd,
                qd_dot,
                qd_ddot,
            )
        return torque_function

    initial_q, initial_qdot, _ = (
        desired_joint_trajectory(0.0)
    )
    initial_state = np.concatenate(
        [
            initial_q+np.deg2rad([12.0, -10.0]),
            initial_qdot*0.0,
        ]
    )

    for name in [
        "PD",
        "PD_plus_gravity",
        "Computed_torque",
    ]:
        controllers[name] = simulate(
            model,
            initial_state,
            make_torque_function(name),
            final_time_s=8.0,
            time_step_s=0.002,
            include_friction=True,
        )

    time = controllers["PD"]["time_s"]
    desired_q = np.array(
        [
            desired_joint_trajectory(value)[0]
            for value in time
        ]
    )

    fig, axes = plt.subplots(
        2,
        1,
        figsize=(10.8, 7.5),
        sharex=True,
    )

    for joint_index, ax in enumerate(axes):
        ax.plot(
            time,
            np.rad2deg(
                desired_q[:, joint_index]
            ),
            linestyle="--",
            linewidth=2.2,
            label="Desired",
        )
        for name, result in controllers.items():
            ax.plot(
                time,
                np.rad2deg(
                    result[
                        "joint_position_rad"
                    ][:, joint_index]
                ),
                linewidth=1.7,
                label=name.replace("_", " "),
            )
        ax.set_ylabel(
            f"q{joint_index+1} [deg]"
        )
        ax.grid(True, alpha=0.3)

    axes[0].legend(
        fontsize=8,
        ncol=2,
    )
    axes[1].set_xlabel("Time [s]")
    fig.suptitle(
        "Dynamics-Based Control Comparison"
    )
    fig.tight_layout()
    fig.savefig(
        FIGURES / "12_computed_torque_tracking.png",
        dpi=190,
    )
    plt.close(fig)

    rows = []
    for name, result in controllers.items():
        error = (
            result["joint_position_rad"]
            - desired_q
        )
        rows.append({
            "controller": name,
            "joint_position_rmse_rad": (
                rmse(
                    result[
                        "joint_position_rad"
                    ],
                    desired_q,
                )
            ),
            "maximum_error_norm_rad": (
                maximum_vector_norm(error)
            ),
            "settling_time_0p03_rad_s": (
                settling_time(
                    time,
                    error,
                    tolerance_rad=0.03,
                )
            ),
            "maximum_torque_norm_nm": (
                maximum_vector_norm(
                    result["joint_torque_nm"]
                )
            ),
            "control_energy_nm2_s": float(
                np.trapz(
                    np.sum(
                        result[
                            "joint_torque_nm"
                        ]**2,
                        axis=1,
                    ),
                    time,
                )
            ),
        })

    return pd.DataFrame(rows), {
        "controllers": controllers,
        "desired_q": desired_q,
    }


def save_animation(
    model: TwoLinkManipulatorDynamics,
    result: dict,
) -> None:
    frame_indices = np.linspace(
        0,
        len(result["time_s"])-1,
        90,
        dtype=int,
    )
    fig, ax = plt.subplots(figsize=(7.6, 7.0))
    trace: list[np.ndarray] = []

    def update(frame_number: int):
        index = frame_indices[frame_number]
        q = result[
            "joint_position_rad"
        ][index]
        points = model.joint_positions(q)
        trace.append(points[-1].copy())
        trace_array = np.asarray(trace)

        ax.clear()
        ax.plot(
            points[:, 0],
            points[:, 1],
            marker="o",
            linewidth=3.5,
            markersize=8,
            label="Two-link robot",
        )
        ax.plot(
            trace_array[:, 0],
            trace_array[:, 1],
            linewidth=1.5,
            label="End-effector trace",
        )

        torque = result[
            "joint_torque_nm"
        ][index]
        ax.text(
            0.02,
            0.97,
            (
                f"time = {result['time_s'][index]:.2f} s\n"
                f"q1 = {np.rad2deg(q[0]):.1f} deg\n"
                f"q2 = {np.rad2deg(q[1]):.1f} deg\n"
                f"tau1 = {torque[0]:.1f} N·m\n"
                f"tau2 = {torque[1]:.1f} N·m"
            ),
            transform=ax.transAxes,
            va="top",
            fontsize=9,
        )
        ax.set_xlim(-1.55, 1.55)
        ax.set_ylim(-1.55, 1.55)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_title(
            "Nonlinear Industrial-Robot Dynamics"
        )
        ax.grid(True, alpha=0.3)
        ax.legend(
            loc="lower right",
            fontsize=8,
        )
        return []

    animation = FuncAnimation(
        fig,
        update,
        frames=range(len(frame_indices)),
        interval=55,
        blit=False,
    )
    animation.save(
        ANIMATIONS
        / "two_link_robot_dynamics.gif",
        writer=PillowWriter(fps=14),
        dpi=82,
    )
    plt.close(fig)


def save_logs(
    prefix: str,
    result: dict,
) -> None:
    pd.DataFrame({
        "time_s": result["time_s"],
        "q1_rad": (
            result["joint_position_rad"][:, 0]
        ),
        "q2_rad": (
            result["joint_position_rad"][:, 1]
        ),
        "q1_dot_rad_s": (
            result["joint_velocity_rad_s"][:, 0]
        ),
        "q2_dot_rad_s": (
            result["joint_velocity_rad_s"][:, 1]
        ),
        "q1_ddot_rad_s2": (
            result[
                "joint_acceleration_rad_s2"
            ][:, 0]
        ),
        "q2_ddot_rad_s2": (
            result[
                "joint_acceleration_rad_s2"
            ][:, 1]
        ),
        "tau_1_nm": (
            result["joint_torque_nm"][:, 0]
        ),
        "tau_2_nm": (
            result["joint_torque_nm"][:, 1]
        ),
        "kinetic_energy_j": (
            result["kinetic_energy_j"]
        ),
        "potential_energy_j": (
            result["potential_energy_j"]
        ),
        "total_energy_j": (
            result["total_energy_j"]
        ),
        "end_effector_x_m": (
            result["end_effector_xy_m"][:, 0]
        ),
        "end_effector_y_m": (
            result["end_effector_xy_m"][:, 1]
        ),
    }).to_csv(
        METRICS / f"{prefix}.csv",
        index=False,
    )


def save_summary(
    mass_table: pd.DataFrame,
    gravity_table: pd.DataFrame,
    coriolis_table: pd.DataFrame,
    validation_table: pd.DataFrame,
    frictionless: dict,
    damped: dict,
    step_result: dict,
    gravity_compensation_table: pd.DataFrame,
    payload_table: pd.DataFrame,
    controller_table: pd.DataFrame,
    controller_results: dict,
    model: TwoLinkManipulatorDynamics,
) -> None:
    mass_table.to_csv(
        METRICS / "mass_matrix_sweep.csv",
        index=False,
    )
    gravity_table.to_csv(
        METRICS / "gravity_torque_samples.csv",
        index=False,
    )
    coriolis_table.to_csv(
        METRICS / "coriolis_speed_sweep.csv",
        index=False,
    )
    validation_table.to_csv(
        METRICS
        / "inverse_forward_dynamics_validation.csv",
        index=False,
    )
    gravity_compensation_table.to_csv(
        METRICS
        / "gravity_compensation_cases.csv",
        index=False,
    )
    payload_table.to_csv(
        METRICS / "payload_torque_sweep.csv",
        index=False,
    )
    controller_table.to_csv(
        METRICS / "controller_comparison.csv",
        index=False,
    )

    save_logs(
        "frictionless_free_motion",
        frictionless,
    )
    save_logs(
        "damped_free_motion",
        damped,
    )
    save_logs(
        "torque_pulse_response",
        step_result,
    )

    for name, result in controller_results[
        "controllers"
    ].items():
        save_logs(
            f"controller_{name.lower()}",
            result,
        )

    q_property = np.deg2rad([30.0, 55.0])
    qdot_property = np.array([0.8, -0.4])
    skew_candidate = (
        model.mass_matrix_derivative(
            q_property,
            qdot_property,
        )
        - 2.0*model.coriolis_matrix(
            q_property,
            qdot_property,
        )
    )
    skew_symmetry_error = float(
        np.linalg.norm(
            skew_candidate
            + skew_candidate.T
        )
    )

    exact_gravity_row = (
        gravity_compensation_table[
            gravity_compensation_table["case"]
            == "exact_gravity_compensation"
        ].iloc[0]
    )

    summary = {
        "series": "Robotics",
        "phase": 5,
        "topic": (
            "Dynamics of industrial robots"
        ),
        "model_equation": (
            "M(q) q_ddot + C(q,q_dot) q_dot "
            "+ g(q) + f(q_dot) = tau"
        ),
        "mass_matrix": {
            "minimum_eigenvalue": float(
                mass_table[
                    "eigenvalue_min"
                ].min()
            ),
            "maximum_condition_number": float(
                mass_table[
                    "condition_number"
                ].max()
            ),
            "minimum_determinant": float(
                mass_table["determinant"].min()
            ),
            "skew_symmetry_property_error": (
                skew_symmetry_error
            ),
        },
        "inverse_forward_consistency": {
            "maximum_acceleration_error_norm_rad_s2": float(
                validation_table[
                    "acceleration_error_norm_rad_s2"
                ].max()
            ),
            "mean_acceleration_error_norm_rad_s2": float(
                validation_table[
                    "acceleration_error_norm_rad_s2"
                ].mean()
            ),
        },
        "energy": {
            "frictionless_energy_drift_percent": (
                energy_drift_percent(
                    frictionless["total_energy_j"]
                )
            ),
            "friction_energy_change_j": float(
                damped["total_energy_j"][-1]
                - damped["total_energy_j"][0]
            ),
        },
        "gravity_compensation": {
            "exact_compensation_acceleration_norm_rad_s2": float(
                exact_gravity_row[
                    "acceleration_norm_rad_s2"
                ]
            ),
        },
        "payload": {
            "maximum_payload_kg": float(
                payload_table[
                    "payload_mass_kg"
                ].max()
            ),
            "joint_1_torque_increase_nm": float(
                payload_table[
                    "tau_1_nm"
                ].iloc[-1]
                - payload_table[
                    "tau_1_nm"
                ].iloc[0]
            ),
            "joint_2_torque_increase_nm": float(
                payload_table[
                    "tau_2_nm"
                ].iloc[-1]
                - payload_table[
                    "tau_2_nm"
                ].iloc[0]
            ),
        },
        "controller_comparison": (
            controller_table.to_dict(
                orient="records"
            )
        ),
        "important_notes": [
            (
                "The mass matrix is symmetric and positive definite "
                "for the tested physical parameters."
            ),
            (
                "The Coriolis matrix is not unique, but the selected "
                "matrix produces the required C(q,q_dot)q_dot vector "
                "and satisfies the skew-symmetry energy property."
            ),
            (
                "Gravity compensation cancels static gravity only "
                "when the model and payload are accurate."
            ),
            (
                "Computed torque uses the nonlinear model inside "
                "the control law and is sensitive to model mismatch."
            ),
            (
                "This is an educational planar two-link model, not "
                "a commercial robot parameter set."
            ),
        ],
    }

    (METRICS / "experiment_summary.json").write_text(
        json.dumps(summary, indent=2),
        encoding="utf-8",
    )

    if mass_table["eigenvalue_min"].min() <= 0.0:
        raise RuntimeError(
            "Mass matrix is not positive definite"
        )
    if (
        validation_table[
            "acceleration_error_norm_rad_s2"
        ].max()
        > 1e-9
    ):
        raise RuntimeError(
            "Inverse/forward dynamics validation failed"
        )
    if skew_symmetry_error > 1e-10:
        raise RuntimeError(
            "Mdot-2C skew-symmetry property failed"
        )
    if (
        exact_gravity_row[
            "acceleration_norm_rad_s2"
        ]
        > 1e-10
    ):
        raise RuntimeError(
            "Exact gravity compensation validation failed"
        )


def main() -> None:
    FIGURES.mkdir(parents=True, exist_ok=True)
    ANIMATIONS.mkdir(parents=True, exist_ok=True)
    METRICS.mkdir(parents=True, exist_ok=True)

    parameters = TwoLinkParameters()
    model = TwoLinkManipulatorDynamics(
        parameters
    )

    frictionless_parameters = TwoLinkParameters(
        viscous_friction_1_nms_rad=0.0,
        viscous_friction_2_nms_rad=0.0,
        coulomb_friction_1_nm=0.0,
        coulomb_friction_2_nm=0.0,
    )
    frictionless_model = (
        TwoLinkManipulatorDynamics(
            frictionless_parameters
        )
    )

    save_dynamics_structure_diagram()
    mass_table = save_mass_matrix_sweep(model)
    gravity_table = save_gravity_torque_map(model)
    coriolis_table = save_coriolis_speed_sweep(model)
    validation_table = inverse_forward_validation(
        model
    )

    frictionless, damped = (
        simulate_energy_cases(
            frictionless_model,
            model,
        )
    )
    step_result = simulate_step_torque(model)
    gravity_compensation_table = (
        gravity_compensation_experiment(model)
    )
    payload_table = payload_experiment(parameters)
    controller_table, controller_results = (
        controller_comparison(model)
    )

    save_animation(model, step_result)
    save_summary(
        mass_table,
        gravity_table,
        coriolis_table,
        validation_table,
        frictionless,
        damped,
        step_result,
        gravity_compensation_table,
        payload_table,
        controller_table,
        controller_results,
        model,
    )

    print(
        "Industrial-robot dynamics project completed successfully."
    )


if __name__ == "__main__":
    main()
