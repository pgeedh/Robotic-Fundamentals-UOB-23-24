# Robotic Fundamentals: study notes

Revision notes on the topics in the [assessment brief](Assessment_description.pdf). They cover general theory, not the coursework answers.

> **Academic integrity:** these are general revision notes, written after the module with AI assistance. They are not official module material or a model answer. Do not copy them into assessed work; cite your sources and follow your university's rules.

## 1. Poses and transforms

A pose is a rotation `R` (3x3) and a position `p` (3x1), combined in one homogeneous transform:

```math
T = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix}, \qquad T^{-1} = \begin{bmatrix} R^\top & -R^\top p \\ 0 & 1 \end{bmatrix}
```

Transforms chain from base to tool: `T_0n = T_01 T_12 ... T_(n-1)n`. Order matters.

## 2. Denavit-Hartenberg parameters (standard convention)

| Parameter | Meaning |
| --- | --- |
| `θ` | rotation about the previous z axis (variable for a revolute joint) |
| `d` | offset along the previous z axis (variable for a prismatic joint) |
| `a` | link length along the new x axis |
| `α` | link twist about the new x axis |

```math
{}^{i-1}T_i = \begin{bmatrix} c\theta & -s\theta\, c\alpha & s\theta\, s\alpha & a\, c\theta \\ s\theta & c\theta\, c\alpha & -c\theta\, s\alpha & a\, s\theta \\ 0 & s\alpha & c\alpha & d \\ 0 & 0 & 0 & 1 \end{bmatrix}
```

The modified (Craig) convention orders these differently. Do not mix the two.

## 3. Forward and inverse kinematics

- **Forward:** joint values to end-effector pose. There is always exactly one answer.
- **Inverse:** pose to joint values. There may be none, one or many answers.

Example, a two-link planar arm with link lengths `l1` and `l2`:

```math
x = l_1 c_1 + l_2 c_{12}, \qquad y = l_1 s_1 + l_2 s_{12}
```

```math
c_2 = \frac{x^2 + y^2 - l_1^2 - l_2^2}{2 l_1 l_2}, \qquad \theta_2 = \mathrm{atan2}\left(\pm\sqrt{1 - c_2^2},\; c_2\right)
```

```math
\theta_1 = \mathrm{atan2}(y, x) - \mathrm{atan2}(l_2 s_2,\; l_1 + l_2 c_2)
```

The `±` gives the elbow-up and elbow-down solutions. If `|c2| > 1`, the point is out of reach.

## 4. Workspace and singularities

- The **reachable workspace** is every point the arm can reach. The **dexterous workspace** is every point it can reach in any orientation.
- To plot a workspace, sweep each joint through its limits and run forward kinematics on every combination.
- A **singularity** is where the Jacobian `J` (which maps joint rates to end-effector velocity) loses rank. Near one, small tool motions can need very large joint speeds.

## 5. Trajectories

| Type | How it works | Trade-off |
| --- | --- | --- |
| Free motion | interpolate in joint space | simple and smooth, tool path is curved |
| Straight line | interpolate the pose, solve IK at each step | predictable path, can hit limits or singularities |
| Obstacle avoidance | add via points or use a planner | path must be checked for the whole arm, not only the tool |

Rest-to-rest time scaling, with `τ = t / T` and `q(t) = q0 + (qf - q0) s(τ)`:

- Cubic: `s = 3τ² - 2τ³` (zero velocity at both ends)
- Quintic: `s = 10τ³ - 15τ⁴ + 6τ⁵` (zero velocity and acceleration at both ends)

## 6. Parallel robots

Several chains connect the base to one moving platform. Compared with a serial arm they are usually stiffer and more precise, with a smaller workspace. Inverse kinematics is often the easy direction.

For a planar leg with upper link `sA`, lower link `L` and platform joint at `(x, y)` relative to the base joint:

```math
(x - s_A c_\theta)^2 + (y - s_A s_\theta)^2 = L^2
```

This has the form `e1 sinθ + e2 cosθ + e3 = 0`, with `e1 = -2 y sA`, `e2 = -2 x sA` and `e3 = x² + y² + sA² - L²`. Substituting `t = tan(θ/2)`:

```math
\theta = 2\arctan\left(\frac{-e_1 \pm \sqrt{e_1^2 + e_2^2 - e_3^2}}{e_3 - e_2}\right)
```

A negative value under the square root means the leg cannot reach that pose.

## 7. Further reading

- Craig, *Introduction to Robotics: Mechanics and Control*
- Siciliano, Sciavicco, Villani and Oriolo, *Robotics: Modelling, Planning and Control*
- Lynch and Park, *Modern Robotics*
- Corke, *Robotics, Vision and Control*
