# Cart-Pole Control Lab

An interactive cart-pole simulator and control laboratory written in Modern C++.

The project is primarily educational: it combines nonlinear simulation, classical
control analysis, and a small real-time UI without turning the codebase into a
generic physics or control framework.

## Features

- Nonlinear cart-pole model with a point-mass pendulum
- Fixed-step real-time simulation (`1 ms`)
- Dear ImGui / GLFW / OpenGL visualisation
- Manual force input, play/pause, reset, and disturbances
- State and force plots using ImPlot
- LQR state-feedback controller for upright stabilisation and cart-position
  tracking
- Adjustable cart-position reference and actuator-force limit
- Separate display of commanded and applied force
- Catch2 tests for model and controller sanity checks
- Jupyter notebook for symbolic derivation, linearisation, controllability, and
  controller design

## Model and conventions

The state is

\[
X = [x, \dot{x}, \theta, \dot{\theta}]^T.
\]

- `x > 0`: cart moves right
- `F > 0`: force on the cart points right
- `theta = 0`: pendulum upright
- `theta > 0`: counter-clockwise rotation
- `theta = pi`: pendulum hanging down

The upright equilibrium is therefore

\[
x = \dot{x} = \theta = \dot{\theta} = 0.
\]

The V1 model contains cart mass `M`, pole point mass `m`, pivot-to-mass distance
`l`, gravity `g`, viscous cart damping `b`, and the external cart force `F`.

## Controller

The runtime controller is a local state-feedback stabiliser around the upright
equilibrium. Its gains are currently designed with Linear Quadratic Regulation
(LQR):

\[
F_{command} = -K (X - X_{reference}),
\qquad
X_{reference} = [x_{reference}, 0, 0, 0]^T.
\]

The actuator limit is applied outside the controller:

\[
F_{applied} = clamp(F_{command}, -F_{max}, F_{max}).
\]

This distinction is shown in the UI because saturation changes the closed-loop
behaviour and limits the region in which the linear controller is reliable.

The notebook also includes a pole-placement design. Both methods produce the
same runtime control-law structure; only the gain vector `K` changes. The C++
controller therefore remains independent of the method used to design its
gains.

## Requirements

- CMake 3.28 or newer
- A C++20 compiler
- GLFW
- OpenGL
- Eigen3
- Ninja (recommended)

The CMake configuration fetches Dear ImGui, ImPlot, and Catch2 automatically.

## Build and run

Configure and build the project:

```sh
cmake -S . -B build -G Ninja
cmake --build build
```

Run the application:

```sh
./build/pendulum_app
```

Run the tests:

```sh
ctest --test-dir build --output-on-failure
```

## Notebook analysis

`notebooks/cart_pole_analysis.ipynb` contains the analysis workflow:

1. derive the nonlinear equations with Lagrange mechanics;
2. construct the nonlinear input/output model;
3. linearise it about the upright equilibrium;
4. inspect open-loop eigenvalues and controllability;
5. design state-feedback gains with pole placement and LQR;
6. simulate the linear and nonlinear closed-loop systems;
7. study the effect of different actuator-force limits.

The Python environment is managed with `uv`:

```sh
uv sync
uv run jupyter lab
```

The notebook is an analysis and design tool. The C++ code remains the definitive
runtime simulator and controller implementation.

## Project layout

```text
src/
  cart_pole.*        Nonlinear model and numerical integration
  controller.*       State-feedback control law
  signals_buffer.*   Plot telemetry ring buffer
  utils.*            Shared numerical utilities, including angle wrapping
  main.cpp           Application, UI, simulation loop, and actuator limit

tests/
  basic_test.cpp     Model and controller tests

notebooks/
  cart_pole_analysis.ipynb
```

## Scope

The project intentionally keeps its architecture flat. Abstractions such as a
generic model, interchangeable integrators, controller hierarchies, observers,
or multithreading should be introduced only when a concrete requirement makes
them useful.
