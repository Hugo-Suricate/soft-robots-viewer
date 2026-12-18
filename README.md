## Soft robots viewer

This is a work in progress project about standard representation and simulation of robots with low levels of softness.
It is intended for serial and parallel robots that can be represented as graphs of rigid links and compliant joints, rather than completely soft robots.
These compliant robots often use [*flexure*](https://en.wikipedia.org/wiki/Flexure) joints to replace standard revolute or prismatic joints, offering more compliance and allowing lower part counts.

The project also involves extending the [*URDF*](https://docs.ros.org/en/humble/Tutorials/Intermediate/URDF/URDF-Main.html) format commonly used in ROS2 to reprensent a large category of compliant robots, including standardized reprensentation of flexures and parallel kinematic chains.

Forward kinematics computation and inverse kinematic solvers should be adapted to this extended format.

The developed viewer is based on the [openrr/k](https://docs.rs/k/latest/k/) libary for kinematic computation and [bevy](https://docs.rs/bevy/latest/bevy/) for 3D rendering.

References and related works :
- [N. Lobontiu, E. Garcia, "Analytical model of displacement amplification and stiffness optimization for a class of flexure-based compliant mechanisms", Computers & Structures, 2003](https://www.sciencedirect.com/science/article/abs/pii/S0045794903003584)
- [M. Chignoli et al., "URDF+: An Enhanced URDF for Robots with Kinematic Loops", 2024](https://arxiv.org/abs/2411.19753)
- [V. Batto et al., "Extended URDF: Accounting for parallel mechanism in robot description", 2025](https://arxiv.org/abs/2504.04767)
