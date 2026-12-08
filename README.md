# Minimum-Fuel Mars Powered-Descent Guidance with Lossless Convexification and MPC

A 3-DOF Mars lander has to fly from 1.5 km up to a landing pad using the least fuel. The physics is nonlinear and the
engine cannot throttle below 30 %, which makes the optimisation **nonconvex**. This project uses **lossless
convexification** to turn it into a **second-order cone program (SOCP)** that a solver finds the global optimum of, with
no initial guess. It then closes the loop with **shrinking-horizon model predictive control (MPC)** and compares that
against open loop in disturbed Monte Carlo runs.

**Author:** Shreshta Agrawal, Department of Aerospace Engineering, IIT Kharagpur

---

## Key results

| What | Result |
|---|---|
| Minimum-fuel landing | **238.7 kg** of fuel (of 400 kg) in **45 s**; shortest feasible flight 42 s |
| Lossless check: max |σ − ‖u‖| | **7 × 10⁻⁶** (the relaxation is exact) |
| Thrust profile | max → min → max (bang-bang), as Pontryagin's principle predicts |
| Plan replayed on the true nonlinear model | lands **4 cm** from the pad at 0.01 m/s |
| One disturbed run | open loop crashes **458 m** away at 72 m/s; MPC lands **17 cm** off at 0.12 m/s |
| 20 random disturbed runs, mean (worst) miss | open loop 262 m (520 m) · MPC 1.49 m (5.2 m) · **MPC + 5 % reserve 0.13 m (0.21 m)** |

---

## The problem

3-DOF point mass: position **r** = (x, y, z), velocity **v**, mass m. Rotation is ignored, and the engine can point in any
direction.

$$\dot{\mathbf r}=\mathbf v,\qquad \dot{\mathbf v}=\frac{\mathbf T}{m}+\mathbf g,\qquad \dot m=-\alpha\lVert\mathbf T\rVert,\qquad \alpha=\frac{1}{I_{sp}\,g_0}$$

Minimise fuel subject to: thrust between 30 % and 80 % (ρ₁ = 4.97 kN, ρ₂ = 13.26 kN), staying above the ground and a 10°
glide-slope cone, landing at the origin with zero velocity, and not using more than the 400 kg of fuel.

| Parameter | Value |
|---|---|
| Mars gravity g | 3.7114 m/s² |
| Wet / dry mass | 1905 / 1505 kg |
| I_sp | 225 s |
| Start position r₀ | (2000, 500, 1500) m |
| Start velocity v₀ | (0, 20, −75) m/s |

Parameters follow the Mars-lander benchmark of Açıkmeşe & Ploen (2007).

---

## How the nonconvex problem becomes convex

**1. The thrust ring.** Because ‖**T**‖ ≥ ρ₁, the allowed thrusts form a hollow ball. The midpoint of two allowed thrusts
(zero) is not allowed, so the set is nonconvex.

**2. Slack variable Γ (the lossless step).**

$$\lVert\mathbf T\rVert\le\Gamma,\qquad \rho_1\le\Gamma\le\rho_2,\qquad \dot m=-\alpha\,\Gamma$$

This is a solid cone cut between two planes, which is convex. Fuel is proportional to Γ, so the optimum never pays for
thrust it doesn't use and ends up on the skin ‖**T**‖ = Γ: a real point of the original ring. Açıkmeşe & Ploen prove
this with Pontryagin's maximum principle; here it is checked numerically.

**3. Change of variables.** With **u** = **T**/m, σ = Γ/m and z = ln m:

$$\dot{\mathbf v}=\mathbf u+\mathbf g,\qquad \dot z=-\alpha\,\sigma,\qquad \lVert\mathbf u\rVert\le\sigma$$

The dynamics are now linear. Without the logarithm, the mass equation would contain a product of unknowns.

**4. Taylor step (the only approximation).** The thrust limits become ρ₁e⁻ᶻ ≤ σ ≤ ρ₂e⁻ᶻ. Expanding e⁻ᶻ around the lightest
possible mass at each time gives a second-order lower bound and a tangent-line upper bound. The tangent lies below the
convex curve, so the upper bound is conservative.

**5. Discretise** into 1 s steps with constant **u** in each step. That is exact for constant acceleration.

The result is a linear cost, linear equalities and "length ≤ linear" cones: an **SOCP**, solved with CVXPY (Clarabel).

---

## Closing the loop: MPC

- **Open loop:** solve once at t = 0 and replay the thrust blindly.
- **Shrinking-horizon MPC:** every second, measure the state, re-solve the SOCP for the time left, apply the first second,
  repeat.
- **Why a 5 % thrust reserve:** the minimum-fuel plan brakes at maximum thrust at the end, so feedback has nothing left to
  correct with. Planning with 95 % of maximum thrust, and releasing the reserve in the final seconds, cuts the worst miss
  from 5.2 m to 0.21 m for about 9 kg more fuel on average.

Every controller is flown on the **true nonlinear model** (RK4, 20 sub-steps per second) with engine clipping, an initial
position and velocity error, and an unknown constant disturbance acceleration.

---

## Figures

| | |
|---|---|
| ![Thrust ring vs convex cone](figures/fig1_ring_vs_cone.png) | ![Fuel vs flight time](figures/fig2_fuel_vs_tf.png) |
| ![Optimal landing](figures/fig3_optimal_landing.png) | ![Open loop vs MPC](figures/fig4_open_vs_mpc.png) |

![Monte Carlo](figures/fig5_monte_carlo.png)

---

## How to run

Open `PDG_3DOF_lossless_convexification.ipynb` in Jupyter or Google Colab and run all cells (Colab: *Runtime → Run all*).

```bash
pip install numpy matplotlib cvxpy clarabel
```

It runs in a few minutes on a laptop CPU. The notebook saves its figures and `results.json` in the folder it runs from.

```
├── PDG_3DOF_lossless_convexification.ipynb
├── figures/          fig1 to fig5
├── results.json      key numbers
└── presentation.pptx
```

---

## Limitations and next steps

- 3-DOF point mass: no attitude dynamics. Next: track the guidance in a 6-DOF simulation with an attitude controller, then
  a full 6-DOF solution with successive convexification (Szmuk & Açıkmeşe, 2018).
- Fixed flight time per solve (found by a sweep). Next: free final time.
- Perfect state measurements and a constant disturbance. Next: state estimation in the loop and time-varying wind.

---

## Reference

B. Açıkmeşe and S. R. Ploen, "Convex Programming Approach to Powered Descent Guidance for Mars Landing,"
*Journal of Guidance, Control, and Dynamics*, 30(5), 2007.
