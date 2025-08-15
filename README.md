# robot_dynamics_and_control
This repository contains code from the robot dynamics and control course from TU Delft Msc of Robotics. The main concepts shown are robust singularity control, task priority control and lastly inverse dynamics control. All methods are applied to simple open chain serial manipulators.

This code is partly made by Luka Peternel as an assignment for Msc students so credit is given to him for great lectures and clear assignments with satisfying learning goals. This repository is mainly to display experience with manipulator control concepts.

---

## Robust Singularity Control
Robust singularity control addresses the challenges that arise when a manipulator approaches singular configurations (for example a fully extended serial manipulator)—positions where the Jacobian matrix loses rank and certain motions become unattainable or require infinite joint velocities. In these regions, standard control lead to instability.

### Solution to Singularity Problems

One solution is to carefully constrain the robot motion, so that it always avoids singular configurations.

A more elegant and general solution is to use the damped least squares method to make a singularity-robust pseudo-inverse [Nakamura 1986]:

  J⁺ = Jᵀ ( J Jᵀ + λ I )⁻¹  
  J⁺ = ( Jᵀ J + λ I )⁻¹ Jᵀ

The damping coefficient λ has a small value.

**Singularity-robust pseudo-inverse** is then used instead of a normal pseudo-inverse in the endpoint controller:
  
  q̇ = J⁺ Kₚ ( xᵣ − x )

### Simulation
![singularity control](figures/singularity_control.gif)
![singularity control traj](figures/singularity_control_traj.png)


---

## Kinematic Task-Priority Control Using Null Space

Pseudo-inverse of Jacobian by itself does not give us direct control over the redundant joint DoF.

Direct control over the redundant joint DoF can be achieved by a **task-priority control** approach using **null space** [Maciejewski 1985]:

  q̇ = J⁺ ẋ + ( I − J⁺ J ) q̇ₙ  
  Endpoint control: J⁺ ẋ  
  Null-space control: (I − J⁺ J) q̇ₙ

The expression (I − J⁺ J) is called null space and does not project any joint motion into the endpoint motion.

### Simulation
![task control](figures/task_priority.gif)
![task control traj](figures/task_priority_traj.png)

---

## Inverse Dynamics

What forces/torques do I need to apply to move the robot in the desired way?

The standard formulation of rigid-body robot dynamics only accounts for the robot dynamics itself:  
  τ = M(q) q̈ + C(q, q̇) q̇ + G(q)

If we want to control a specific part of the robot, like a hand (endpoint), to perform manipulation tasks, we need to add endpoint force to the formulation:  
  τ_c = τ_dyn + Jᵀ(q) F  
  τ_dyn = M(q) q̈ + C(q, q̇) q̇ + G(q)

Endpoint force can then be used to design a **Cartesian impedance controller** for position-tracking tasks:  
  F = K (x_r − x) − D ẋ

### Simulation
![inverse dynamics control](figures/inverse_dynamic_control.gif)
![inverse dynamics control traj](figures/dynamics_traj.png)

---

# References
**1.** Nakamura, Y., & Hanafusa, H. (1986). Inverse kinematic solutions with singularity robustness for robot manipulator control. Journal of Dynamic Systems, Measurement, and Control, 108(3), 163–171.

**2.** Maciejewski, A. A., & Klein, C. A. (1985). Obstacle avoidance for kinematically redundant manipulators in dynamically varying environments. The International Journal of Robotics Research, 4(3), 109–117.

