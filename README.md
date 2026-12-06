# Singularity-Aware Velocity Control for a 3-Joint Manipulator — Showcase

![MATLAB](https://img.shields.io/badge/MATLAB-R2018b%2B-0076A8)
![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB)
![Simscape](https://img.shields.io/badge/Simscape-Multibody-E16737)
![Status](https://img.shields.io/badge/manuscript-in%20preparation-lightgrey)

Selected code and simulation results related to the manuscript
**"Certified Singularity-Aware Velocity Governor for a Three-Joint Manipulator under Model Uncertainty"**
(T. M. Tran, D. Q. Dinh — HCMUTE, *manuscript in preparation*).

> **Scope of this repository.** This is a public **showcase** for portfolio purposes. It contains the arm
> model, a standard baseline that illustrates the problem, and headline results. The proposed method,
> its analysis and all scripts that produce the paper's results are not public until the paper is published.

---

## The problem

Near a kinematic singularity a resolved-rate controller must choose between **speed** and **accuracy**.
`matlab/demo_singularity.m` drives the tool point at 0.1 m/s toward 99.9 % of full reach with the
standard damped-least-squares (DLS) inverse:

![Fixed-damping trade-off near a singularity](figures/demo_singularity.png)

| Method (same CLIK loop) | Peak joint speed | Tool-point error during the approach |
|---|---|---|
| Pseudo-inverse | 9.87 rad/s | < 0.1 mm |
| DLS, λ = 10⁻³ | 9.61 rad/s | < 0.1 mm |
| DLS, λ = 5·10⁻² | 1.41 rad/s | up to 11.6 mm |

*Limit: 2 rad/s. Small damping breaks the joint-speed limit; large damping respects it but loses accuracy.
No single fixed damping value works everywhere.*

## The work

The manuscript proposes a velocity governor that keeps accuracy and joint-speed limits near singularities,
remains valid under link-length errors, and is tracked by a computed-torque controller with integral action.
The arm studied:

![Arm geometry](figures/Fig1_arm_3D_final.png)

## Headline results (simulation)

| Result | Proposed governor | Best fixed baseline |
|---|---|---|
| Feasible requests on a 329-case grid | **282 / 329 (85.7 %)** | 241 / 329 (73.3 %) |
| Simscape Multibody cross-check, 30° approach: peak joint speed (limit 2 rad/s) | **1.05 rad/s** | 1.89 rad/s |

Results come from MATLAB, Python and Simscape Multibody models. **No hardware experiment** is reported.

## What is in this repository

```
.
├── matlab/
│   ├── demo_singularity.m     # the trade-off demo above
│   └── lib/
│       ├── arm_params.m       # geometry and inertia of the arm
│       ├── fk3.m              # forward kinematics of the R-R-R arm
│       ├── jac3.m             # analytic 3x3 position Jacobian
│       └── dls_qdot.m         # damped-least-squares joint velocity
├── python/
│   └── demo_singularity.py    # Python twin of the demo (produced the figure)
└── figures/
```

## How to run

**MATLAB** (R2018b or later):
```matlab
cd matlab
demo_singularity
```

**Python** (3.10+):
```bash
pip install numpy matplotlib
cd python
python demo_singularity.py
```

## Skills demonstrated

- Kinematic modeling of a 3-DOF arm, analytic Jacobian, singular-value analysis
- Damped-least-squares and closed-loop inverse kinematics (CLIK)
- Computed-torque control; Euler–Lagrange dynamics (symbolic, MATLAB)
- Large simulation studies with baseline comparisons; cross-checks in Simscape Multibody
- MATLAB ↔ Python reimplementation

## Authors

**Thien M. Tran** and **Dat Q. Dinh** — Robot & AI Technology Convergence Laboratory (RATECT),
Ho Chi Minh City University of Technology and Engineering (HCMUTE), Vietnam.

Contact: Dinh Quoc Dat · datquocdinh.mechatronics@gmail.com ·
[LinkedIn](https://www.linkedin.com/in/dinh-quoc-dat-056329415/)

---

© 2026 the authors. Shared for portfolio purposes; no license is granted for reuse until the paper is published.
