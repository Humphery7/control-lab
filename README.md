# Autonomous Navigation Control Lab

An interactive 3D laboratory for learning control systems. A virtual car drives a closed track while you switch between six steering controllers, tune their parameters live, and watch how the maths turns into behaviour.

The 3D scene is only for display. All vehicle dynamics and controller calculations are implemented numerically in code, and no controller is given an advantage.

## Quick start

1. Open `control-lab.html` in a modern browser (Chrome, Edge, Firefox, Safari).
2. An internet connection is needed on first load, because Three.js (r128) is loaded from cdnjs.

There is no build step and no dependencies to install. To host it, upload the single file to any static host, for example GitHub Pages, Netlify or Cloudflare Pages.

## What you can do

- **Choose a controller:** PID, Pure Pursuit, Stanley, LQR, MPC or Adaptive PID.
- **Tune live:** every parameter has a slider and a number input, and changes apply immediately. "Reset to defaults" restores the selected controller.
- **Change the conditions:** target speed, cross-track sensor noise, road curviness, curvature feedforward and PID anti-windup.
- **Disturb the vehicle:** the Disturb button pushes the car 2 m sideways so you can measure recovery.
- **Control the run:** pause, resume, reset, replay and 1x, 2x or 4x speed.
- **Change the view:** third-person, top-down, or a free camera (drag to orbit, scroll to zoom).
- **Run guided experiments:** six presets that set up the conditions and explain what to look for.
- **Read the maths:** each controller has a panel covering the problem, formulation, variables, parameter effects, strengths, weaknesses and when to choose it.

## Vehicle model

Kinematic bicycle model, wheelbase L = 2.7 m, reference point at the rear axle:

```
x' = v cos(theta)
y' = v sin(theta)
theta' = (v / L) tan(delta)
v' = a
```

The steering actuator is a rate-limited first-order lag (time constant 0.1 s, rate limit 0.8 rad/s, angle limit 0.55 rad). Integration uses RK4 at a fixed 0.02 s step (50 Hz).

**Assumptions:** no tyre slip, no tyre forces, low lateral acceleration.
**Limitation:** there is no understeer or body slip, so high-speed results are optimistic. The `Models` table in the code is where a dynamic bicycle model can be added later.

## Controllers

| Controller | Law |
|---|---|
| PID | `delta = -(Kp e + Ki ∫e + Kd de/dt)` plus optional feedforward |
| Pure Pursuit | `delta = atan(2 L sin(alpha) / Ld)` |
| Stanley | `delta = -psi_e - atan(k e / (ks + v))` plus optional feedforward |
| LQR | `delta = -K [e, psi_e]` with K from the discrete Riccati equation, recomputed as speed changes |
| MPC | Constrained quadratic programme over N steps of 0.1 s, solved by coordinate descent, first input applied |
| Adaptive PID | PID whose Kp adapts to the error and whose Kd is scheduled from speed |

Here `e` is cross-track error, `psi_e` is heading error and `kappa` is path curvature. Feedforward is `atan(L kappa)`. LQR and MPC use the linear error model `e' = v psi_e`, `psi_e' = (v / L) delta - v kappa`.

**Speed control:** all cases share a PI controller tracking the lower of the target speed and a curvature-limited speed.

## Metrics

| Metric | Meaning |
|---|---|
| Rise time | Time for the error to fall from 90 % to 10 % of the initial or disturbance offset |
| Settling time | Time until the error stays within 5 % of that offset |
| Overshoot | Opposite-side peak error as a percentage of the offset |
| Steady-state error | Mean absolute error over the last 3 s |
| Peak error, MAE, RMSE | Computed over the run since the last reset |
| Control effort | RMS steering angle, plus total variation of steering |
| Oscillation and stability | Error sign changes in the last 10 s, and a diverging, oscillatory or stable label |

Hover over a metric in the app for a short description.

## Guided experiments

PID with too high a Kp, integral windup, derivative noise amplification, sharp turns at speed, MPC with a short horizon, and Pure Pursuit lookahead.

## Known limitations

- Controller defaults have not been tuned across all conditions, so some settings may behave poorly.
- Side-by-side controller comparison with overlaid trajectories is not implemented yet.
- There are no obstacles.
- Sensor noise is applied to the cross-track measurement only, so Pure Pursuit, which uses vehicle pose, is not affected by it.
- The code is plain JavaScript in one file, not TypeScript.

## Roadmap

- Controller comparison mode with identical conditions and overlaid trajectories
- Obstacles and additional disturbance types
- Dynamic bicycle model with tyre forces
- TypeScript project structure with a bundler

## Tech

Three.js r128, custom canvas charts, no build tools.
