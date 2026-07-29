<div align="center">

# Dynamics of Industrial Robots

### Mass Matrix · Coriolis and Centrifugal Effects · Gravity · Friction · Payload · Forward Dynamics · Inverse Dynamics · Energy · Gravity Compensation · Computed-Torque Control

**Robotics Series — Phase 5**

</div>

---

## Project Objective

Kinematics explains geometry.

Dynamics explains motion caused by forces and torques.

The fundamental robot equation is:

```text
M(q)q_ddot
+
C(q,q_dot)q_dot
+
g(q)
+
f(q_dot)
=
tau
```

This repository implements a complete analytical dynamics model for a planar two-link industrial manipulator.

The project includes:

- Link masses and inertias.
- Centers of mass.
- Mass matrix.
- Coriolis matrix.
- Centrifugal and Coriolis torque vector.
- Gravity torque vector.
- Viscous friction.
- Smoothed Coulomb friction.
- Payload dynamics.
- Forward dynamics.
- Inverse dynamics.
- RK4 simulation.
- Kinetic energy.
- Potential energy.
- Total mechanical energy.
- Energy conservation.
- Frictional energy dissipation.
- Gravity compensation.
- Applied-torque response.
- Inverse/forward dynamics validation.
- Mass-matrix positive-definiteness validation.
- Skew-symmetry energy-property validation.
- PD, PD with gravity compensation, and computed-torque comparison.
- Figures, animation, tests, CSV logs, JSON metrics, and questions with answers.

---

# 1. Kinematics versus Dynamics

Kinematics asks:

```text
Where is the robot?
```

```text
How fast is it moving?
```

Dynamics asks:

```text
What torque creates that motion?
```

```text
What acceleration results from a torque?
```

---

# 2. Dynamic Equation

```text
M(q)q_ddot
+
C(q,q_dot)q_dot
+
g(q)
+
f(q_dot)
=
tau
```

Where:

```text
q
=
joint position
```

```text
q_dot
=
joint velocity
```

```text
q_ddot
=
joint acceleration
```

```text
tau
=
joint torque
```

---

# 3. Mass Matrix

```text
M(q)
```

describes configuration-dependent inertia.

It relates joint acceleration to inertial torque:

```text
tau_inertia
=
M(q)q_ddot
```

---

# 4. Why Inertia Depends on Configuration

When links move, their masses change position relative to each joint.

An extended arm has different effective inertia from a folded arm.

Therefore:

```text
M
```

depends on:

```text
q
```

---

# 5. Mass-Matrix Properties

For a physical rigid robot:

```text
M(q)
=
M(q)^T
```

and:

```text
M(q)
is positive definite
```

Therefore:

```text
x^T M(q) x > 0
```

for every nonzero x.

---

# 6. Physical Meaning of Positive Definiteness

Kinetic energy is:

```text
K
=
1/2
q_dot^T
M(q)
q_dot
```

A physical robot must have positive kinetic energy for nonzero joint velocity.

---

# 7. Two-Link Mass Matrix

For the planar two-link arm:

```text
M
=
[
M11 M12
M12 M22
]
```

The off-diagonal term represents dynamic coupling between joints.

---

# 8. Dynamic Coupling

Torque at joint 1 can accelerate joint 2.

Torque at joint 2 can affect joint 1.

The joints are not independent because links share motion and mass.

---

# 9. Coriolis and Centrifugal Effects

```text
C(q,q_dot)q_dot
```

contains velocity-dependent torque.

These terms appear when joint velocities are nonzero.

---

# 10. Centrifugal Term

A centrifugal term is often proportional to:

```text
q_dot_i^2
```

It exists because rotating masses tend to move outward.

---

# 11. Coriolis Term

A Coriolis term often contains products:

```text
q_dot_i*q_dot_j
```

It represents coupling between simultaneous joint motions.

---

# 12. Velocity Dependence

When velocity doubles, many Coriolis and centrifugal terms grow approximately with velocity squared.

At high speed, these terms become important.

---

# 13. Coriolis Matrix Is Not Unique

Different matrices:

```text
C(q,q_dot)
```

can produce the same vector:

```text
C(q,q_dot)q_dot
```

The physical torque vector is what matters.

A useful convention also satisfies an energy property.

---

# 14. Skew-Symmetry Property

For a standard robot representation:

```text
M_dot
-
2C
```

is skew symmetric.

Therefore:

```text
x^T
(
M_dot-2C
)
x
=
0
```

This property is important in stability and energy proofs.

---

# 15. Gravity Vector

```text
g(q)
```

is the joint torque required to balance gravity at a static configuration.

It depends on:

- Link masses.
- Center-of-mass locations.
- Link lengths.
- Payload.
- Gravity.
- Joint angles.

---

# 16. Static Equilibrium

At rest:

```text
q_dot = 0
```

```text
q_ddot = 0
```

Ignoring friction:

```text
tau
=
g(q)
```

---

# 17. Gravity Compensation

Apply:

```text
tau
=
g(q)
```

Then ideal static acceleration is:

```text
q_ddot
=
0
```

---

# 18. Gravity-Compensation Limitation

Exact cancellation requires an accurate model.

Errors in:

- Payload mass.
- Center of mass.
- Joint angle.
- Gravity direction.
- Link parameters.

create residual acceleration.

---

# 19. Friction

The model includes:

```text
viscous friction
+
smoothed Coulomb friction
```

---

# 20. Viscous Friction

```text
tau_viscous
=
b*q_dot
```

It grows linearly with speed.

---

# 21. Coulomb Friction

Ideal Coulomb friction is approximately:

```text
tau_coulomb
=
F_c*sign(q_dot)
```

It has nearly constant magnitude and opposes motion.

---

# 22. Smoothed Coulomb Friction

The project uses:

```text
F_c*tanh(
q_dot/epsilon
)
```

This avoids the discontinuity of:

```text
sign(q_dot)
```

near zero velocity.

---

# 23. Static Friction

Real robots may have stiction.

Stiction means a larger torque may be needed to initiate motion than to maintain motion.

The present model does not include a full stick-slip friction law.

---

# 24. Payload

A payload at the end effector changes:

- Mass matrix.
- Gravity torque.
- Coriolis coupling.
- Required actuator torque.
- Acceleration capability.
- Controller performance.

---

# 25. Payload Leverage

A payload far from the joint creates large torque because:

```text
torque
=
force
*
moment arm
```

The same payload is harder to carry when the robot is extended.

---

# 26. Forward Dynamics

Known:

```text
q
q_dot
tau
```

Calculate:

```text
q_ddot
```

Equation:

```text
q_ddot
=
M(q)^(-1)
[
tau
-
C(q,q_dot)q_dot
-
g(q)
-
f(q_dot)
]
```

---

# 27. Forward-Dynamics Use

Forward dynamics is used for:

- Simulation.
- Digital twins.
- Controller testing.
- Collision response.
- Motion prediction.
- Model-based reinforcement learning.

---

# 28. Inverse Dynamics

Known:

```text
q
q_dot
q_ddot
```

Calculate:

```text
tau
```

Equation:

```text
tau
=
M(q)q_ddot
+
C(q,q_dot)q_dot
+
g(q)
+
f(q_dot)
```

---

# 29. Inverse-Dynamics Use

Inverse dynamics is used for:

- Feedforward torque.
- Computed-torque control.
- Motor sizing.
- Trajectory feasibility.
- Payload analysis.
- Torque prediction.

---

# 30. Inverse/Forward Consistency

A strong model check is:

1. Choose q, q_dot, and q_ddot.
2. Calculate torque with inverse dynamics.
3. Apply that torque to forward dynamics.
4. Recover the original q_ddot.

The reconstruction error should be near floating-point roundoff.

---

# 31. Lagrange Method

The Lagrange method uses:

```text
L
=
K-U
```

Where:

```text
K
=
kinetic energy
```

```text
U
=
potential energy
```

Equation:

```text
d/dt(
partial L/partial q_dot_i
)
-
partial L/partial q_i
=
tau_i
```

---

# 32. Newton-Euler Method

Newton-Euler dynamics applies force and moment balances to every link.

It is commonly implemented recursively.

Advantages:

- Computational efficiency.
- Natural force propagation.
- Useful for many-link robots.

---

# 33. Lagrange versus Newton-Euler

Lagrange:

- Systematic symbolic derivation.
- Energy based.
- Convenient for small models.

Newton-Euler:

- Recursive.
- Efficient for many links.
- Natural for implementation.

Both produce equivalent rigid-body dynamics when applied correctly.

---

# 34. Kinetic Energy

```text
K
=
1/2
q_dot^T
M(q)
q_dot
```

It depends on position and velocity because the inertia matrix changes with configuration.

---

# 35. Potential Energy

Potential energy is determined by link and payload heights.

For the planar vertical arm, it contains:

```text
sin(q1)
```

and:

```text
sin(q1+q2)
```

---

# 36. Total Mechanical Energy

```text
E
=
K+U
```

For an ideal frictionless robot with zero applied torque:

```text
E
```

should remain constant.

---

# 37. Energy Exchange

During free motion:

```text
potential energy
↔
kinetic energy
```

The total remains constant in the ideal model.

---

# 38. Energy Dissipation

With friction:

```text
total mechanical energy decreases
```

The lost mechanical energy becomes heat.

---

# 39. Numerical Integration

The simulation uses fourth-order Runge-Kutta.

RK4 evaluates the dynamics four times per integration step.

It is more accurate than basic forward Euler for the same small step.

---

# 40. Numerical Energy Drift

Even a correct frictionless model may show small numerical energy drift.

Causes:

- Finite time step.
- Floating-point arithmetic.
- Non-symplectic integration.

Reducing the step generally reduces drift.

---

# 41. Torque Pulse

A torque pulse demonstrates:

- Nonlinear acceleration.
- Gravity interaction.
- Joint coupling.
- Friction.
- Continued motion after torque removal.

---

# 42. Zero Torque Does Not Mean Zero Acceleration

When:

```text
tau = 0
```

gravity and velocity coupling can still create acceleration.

---

# 43. Zero Velocity Does Not Mean Zero Torque

A static horizontal robot may require large gravity torque even when:

```text
q_dot = 0
```

---

# 44. Decoupled Approximation

A simplified controller may treat each joint as an independent second-order system.

This ignores:

- Off-diagonal inertia.
- Coriolis coupling.
- Gravity coupling.
- Payload effects.

The approximation may work only for slow or limited motion.

---

# 45. PD Joint Control

Basic joint-space PD:

```text
tau
=
Kp(
q_desired-q
)
+
Kd(
q_dot_desired-q_dot
)
```

It does not explicitly cancel gravity or nonlinear coupling.

---

# 46. PD with Gravity Compensation

```text
tau
=
Kp*position_error
+
Kd*velocity_error
+
g(q)
```

This reduces steady gravity error.

---

# 47. Computed-Torque Control

Computed torque uses the nonlinear model.

```text
v
=
q_ddot_desired
+
Kd(
q_dot_desired-q_dot
)
+
Kp(
q_desired-q
)
```

Then:

```text
tau
=
M(q)v
+
C(q,q_dot)q_dot
+
g(q)
+
f(q_dot)
```

---

# 48. Feedback Linearization

With a perfect model:

```text
q_ddot
=
v
```

The nonlinear robot behaves like decoupled linear error dynamics.

This is called feedback linearization.

---

# 49. Computed-Torque Limitation

Performance degrades when model parameters are wrong.

Examples:

- Unknown payload.
- Friction error.
- Flexible links.
- Gear backlash.
- Motor dynamics.
- Unmodeled delay.

---

# 50. Robustness

A real controller may add:

- Integral action.
- Disturbance observer.
- Adaptive control.
- Robust control.
- Sliding-mode terms.
- Learning compensation.
- Torque saturation handling.

---

# 51. Actuator Saturation

Real motors have torque limits.

If required inverse-dynamics torque exceeds the limit:

- Tracking error increases.
- Desired acceleration is infeasible.
- Thermal load rises.
- Safety limits may activate.

---

# 52. Motor Sizing

Inverse-dynamics simulation helps estimate:

- Peak torque.
- Continuous torque.
- RMS torque.
- Speed.
- Power.
- Gear ratio.
- Thermal demand.

---

# 53. Mechanical Power

Joint mechanical power is:

```text
P_i
=
tau_i*q_dot_i
```

Total robot power:

```text
P
=
sum(
tau_i*q_dot_i
)
```

Positive power adds mechanical energy.

Negative power may correspond to braking or regeneration.

---

# 54. Dynamic Feasibility

A geometric trajectory may be reachable but dynamically infeasible.

Reasons:

- Excessive torque.
- Excessive speed.
- Excessive acceleration.
- Excessive power.
- Payload limitation.
- Vibration.

---

# 55. Rigid-Body Assumption

The model assumes rigid links.

Real links and transmissions deform.

Flexible dynamics may create:

- Vibration.
- Resonance.
- Tracking error.
- Tool deflection.
- Stability limitations.

---

# 56. Motor and Gear Dynamics

The present model applies torque directly at joints.

A higher-fidelity model may include:

- Motor electrical dynamics.
- Rotor inertia.
- Gear ratio.
- Gear efficiency.
- Gear elasticity.
- Backlash.
- Current limits.

---

# 57. Parameter Identification

Robot dynamic parameters can be estimated from measured:

```text
q
q_dot
q_ddot
tau
```

The model can often be written linearly in unknown parameter combinations:

```text
tau
=
Y(q,q_dot,q_ddot)
theta
```

Where:

```text
Y
=
regressor matrix
```

```text
theta
=
dynamic parameter vector
```

---

# 58. Dynamic Parameter Identifiability

Not every physical mass and inertia can always be identified independently.

Often only base parameter combinations are observable from joint data.

---

# 59. Dynamics and Trajectory Planning

Trajectory planning must provide:

```text
q(t)
q_dot(t)
q_ddot(t)
```

Inverse dynamics then predicts required torque.

The next phase plans end-effector trajectories.

---

# 60. Dynamics and Control

Dynamics is required for:

- Torque control.
- Computed torque.
- Operational-space control.
- Force control.
- Impedance control.
- Model predictive control.
- Safe acceleration limits.

---

# 61. Generated Results

## Dynamics Structure

<p align="center">
<img src="./results/figures/01_robot_dynamics_structure.png" width="950">
</p>

## Mass Matrix

<p align="center">
<img src="./results/figures/02_mass_matrix_elements.png" width="930">
</p>

## Mass-Matrix Eigenvalues

<p align="center">
<img src="./results/figures/03_mass_matrix_eigenvalues.png" width="930">
</p>

## Gravity Torques

<p align="center">
<img src="./results/figures/04_gravity_torque_maps.png" width="950">
</p>

## Coriolis Coupling

<p align="center">
<img src="./results/figures/05_coriolis_velocity_coupling.png" width="930">
</p>

## Dynamics Validation

<p align="center">
<img src="./results/figures/06_inverse_forward_dynamics_validation.png" width="900">
</p>

## Energy Conservation

<p align="center">
<img src="./results/figures/07_frictionless_energy_conservation.png" width="930">
</p>

## Energy Dissipation

<p align="center">
<img src="./results/figures/08_friction_energy_dissipation.png" width="930">
</p>

## Torque Pulse

<p align="center">
<img src="./results/figures/09_torque_pulse_response.png" width="930">
</p>

## Gravity Compensation

<p align="center">
<img src="./results/figures/10_gravity_compensation.png" width="900">
</p>

## Payload Effect

<p align="center">
<img src="./results/figures/11_payload_torque_effect.png" width="930">
</p>

## Computed-Torque Tracking

<p align="center">
<img src="./results/figures/12_computed_torque_tracking.png" width="930">
</p>

## Animation

<p align="center">
<img src="./results/animations/two_link_robot_dynamics.gif" width="820">
</p>

---

# 62. Result Files

```text
results/figures/01_robot_dynamics_structure.png
results/figures/02_mass_matrix_elements.png
results/figures/03_mass_matrix_eigenvalues.png
results/figures/04_gravity_torque_maps.png
results/figures/05_coriolis_velocity_coupling.png
results/figures/06_inverse_forward_dynamics_validation.png
results/figures/07_frictionless_energy_conservation.png
results/figures/08_friction_energy_dissipation.png
results/figures/09_torque_pulse_response.png
results/figures/10_gravity_compensation.png
results/figures/11_payload_torque_effect.png
results/figures/12_computed_torque_tracking.png
results/animations/two_link_robot_dynamics.gif
results/metrics/mass_matrix_sweep.csv
results/metrics/gravity_torque_samples.csv
results/metrics/coriolis_speed_sweep.csv
results/metrics/inverse_forward_dynamics_validation.csv
results/metrics/frictionless_free_motion.csv
results/metrics/damped_free_motion.csv
results/metrics/torque_pulse_response.csv
results/metrics/gravity_compensation_cases.csv
results/metrics/payload_torque_sweep.csv
results/metrics/controller_comparison.csv
results/metrics/controller_pd.csv
results/metrics/controller_pd_plus_gravity.csv
results/metrics/controller_computed_torque.csv
results/metrics/experiment_summary.json
```

---

# 63. Project Structure

```text
python-industrial-robot-dynamics/
├── README.md
├── requirements.txt
├── run.py
├── src/
│   ├── models/
│   │   └── two_link_dynamics.py
│   ├── simulation/
│   │   └── integrator.py
│   ├── controllers/
│   │   └── joint_control.py
│   └── analysis/
│       └── metrics.py
├── experiments/
│   └── industrial_robot_dynamics.py
├── tests/
│   └── test_dynamics.py
├── results/
│   ├── figures/
│   ├── animations/
│   └── metrics/
└── docs/
    └── exam_notes_ar.md
```

---

# 64. Installation and Run

```bash
git clone https://github.com/suleiman994/Python-Industrial-Robot-Dynamics.git
cd Python-Industrial-Robot-Dynamics
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python3 run.py
pytest -q
```

---

# 65. Questions and Answers

## 1. What is the robot dynamics equation?

**Answer:**

```text
M(q)q_ddot+C(q,q_dot)q_dot+g(q)+f(q_dot)=tau
```

## 2. What does M represent?

**Answer:** Configuration-dependent joint-space inertia.

## 3. What does C q-dot represent?

**Answer:** Coriolis and centrifugal torque.

## 4. What does g represent?

**Answer:** Gravity torque.

## 5. What does f represent?

**Answer:** Friction torque.

## 6. What is the input to forward dynamics?

**Answer:** Position, velocity, and joint torque.

## 7. What is its output?

**Answer:** Joint acceleration.

## 8. What is the input to inverse dynamics?

**Answer:** Position, velocity, and acceleration.

## 9. What is its output?

**Answer:** Required joint torque.

## 10. Why does M depend on q?

**Answer:** Effective inertia changes as link geometry changes.

## 11. Is M symmetric?

**Answer:** Yes, for the standard rigid-body model.

## 12. Is M positive definite?

**Answer:** Yes, for physical positive masses and inertias.

## 13. Why must M be positive definite?

**Answer:** Kinetic energy must be positive for nonzero velocity.

## 14. What is kinetic energy?

**Answer:**

```text
K=1/2*q_dot^T*M(q)*q_dot
```

## 15. What is dynamic coupling?

**Answer:** Motion or torque at one joint affects another joint.

## 16. Which mass-matrix terms represent coupling?

**Answer:** Off-diagonal terms.

## 17. What creates centrifugal torque?

**Answer:** Squared joint-speed terms.

## 18. What creates Coriolis torque?

**Answer:** Products of different joint velocities.

## 19. Does C have one unique matrix form?

**Answer:** No, but C q-dot must represent the correct physical vector.

## 20. What useful property does M-dot minus 2C have?

**Answer:** It is skew symmetric.

## 21. Why is that property important?

**Answer:** It supports energy and stability proofs.

## 22. What is gravity compensation?

**Answer:** Applying torque equal to the gravity vector.

## 23. What is ideal static acceleration under exact gravity compensation?

**Answer:** Zero.

## 24. Why can gravity compensation fail on hardware?

**Answer:** Model, payload, angle, or friction errors.

## 25. What is viscous friction?

**Answer:**

```text
b*q_dot
```

## 26. What is Coulomb friction?

**Answer:** Approximately constant-magnitude torque opposing motion.

## 27. Why smooth Coulomb friction?

**Answer:** To avoid a discontinuity at zero velocity.

## 28. What does payload change?

**Answer:** Inertia, gravity, coupling, and required torque.

## 29. Why does payload torque increase with reach?

**Answer:** The moment arm increases.

## 30. What is forward-dynamics equation?

**Answer:**

```text
q_ddot
=
M^(-1)
(
tau-Cq_dot-g-f
)
```

## 31. What is inverse-dynamics equation?

**Answer:**

```text
tau
=
Mq_ddot+Cq_dot+g+f
```

## 32. How is dynamics consistency tested?

**Answer:** Inverse dynamics generates torque, then forward dynamics reconstructs acceleration.

## 33. What is the expected consistency error?

**Answer:** Near floating-point roundoff.

## 34. What is the Lagrangian?

**Answer:**

```text
L=K-U
```

## 35. What is the Euler-Lagrange equation?

**Answer:**

```text
d/dt(partial L/partial q_dot_i)
-
partial L/partial q_i
=
tau_i
```

## 36. What is Newton-Euler dynamics?

**Answer:** Recursive force and moment balance across links.

## 37. Which method is often computationally efficient for many links?

**Answer:** Recursive Newton-Euler.

## 38. What is total mechanical energy?

**Answer:**

```text
E=K+U
```

## 39. What happens to energy without torque and friction?

**Answer:** It remains constant ideally.

## 40. What happens with friction?

**Answer:** Mechanical energy decreases.

## 41. Why may numerical energy drift occur?

**Answer:** Finite time step and floating-point integration error.

## 42. What integrator is used?

**Answer:** Fourth-order Runge-Kutta.

## 43. Does zero torque imply zero acceleration?

**Answer:** No, gravity and velocity coupling may accelerate the robot.

## 44. Does zero velocity imply zero torque?

**Answer:** No, gravity compensation may still require torque.

## 45. What is basic PD torque?

**Answer:**

```text
Kp(q_d-q)+Kd(q_dot_d-q_dot)
```

## 46. What is PD with gravity compensation?

**Answer:** PD torque plus g(q).

## 47. What is computed-torque control?

**Answer:** Model-based nonlinear cancellation plus desired linear error dynamics.

## 48. What is the commanded computed-torque acceleration?

**Answer:**

```text
v
=
q_ddot_d
+
Kd(q_dot_d-q_dot)
+
Kp(q_d-q)
```

## 49. What torque is applied?

**Answer:**

```text
tau=Mv+Cq_dot+g+f
```

## 50. What is feedback linearization?

**Answer:** Cancelling modeled nonlinear dynamics so the closed-loop acceleration follows a linear command.

## 51. What is computed torque sensitive to?

**Answer:** Model mismatch.

## 52. Give examples of model mismatch.

**Answer:** Unknown payload, friction, flexibility, delay, and motor dynamics.

## 53. What is mechanical joint power?

**Answer:**

```text
P_i=tau_i*q_dot_i
```

## 54. Why is inverse dynamics useful for motor sizing?

**Answer:** It predicts required torque, speed, and power.

## 55. Can a kinematically valid path be dynamically impossible?

**Answer:** Yes.

## 56. Why?

**Answer:** It may require excessive torque, speed, acceleration, or power.

## 57. What does the rigid-body model neglect?

**Answer:** Link flexibility, backlash, motor electrical dynamics, and structural vibration.

## 58. What data are used for dynamic identification?

**Answer:** Joint position, velocity, acceleration, and torque.

## 59. What is a dynamic regressor?

**Answer:**

```text
tau=Y(q,q_dot,q_ddot)theta
```

## 60. What is the next robotics topic?

**Answer:** Planning the end-effector trajectory.

---

# 66. Robotics Series Roadmap

- [x] Phase 1: Industrial robot configurations
- [x] Phase 2: Forward kinematics of industrial robots
- [x] Phase 3: Inverse kinematics and multiple solutions
- [x] Phase 4: Jacobian, velocity kinematics, and singularities
- [x] Phase 5: Dynamics of industrial robots
- [ ] Phase 6: End-effector trajectory planning
- [ ] Phase 7: Autonomous robot trajectory planning
- [ ] Phase 8: Autonomous vehicle modeling and control
- [ ] Phase 9: Environment identification, perception, and mapping
- [ ] Phase 10: Integrated robotics control project
