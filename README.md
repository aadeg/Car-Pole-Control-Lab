# Cart-Pole Control Lab

An interactive cart-pole simulator and control laboratory written in Modern C++.

The project is primarily educational: it combines nonlinear simulation, classical
control analysis, and a small real-time UI without turning the codebase into a
generic physics or control framework.

## Features

- Nonlinear cart-pole model with a point-mass pendulum
- Configurable fixed-step real-time simulation (`1 ms` by default)
- Dear ImGui / GLFW / OpenGL visualisation
- Manual force input, play/pause, reset, and disturbances
- State, force, energy, and swing-up acceleration plots using ImPlot
- Energy-based swing-up controller
- LQR state-feedback controller for upright stabilisation and cart-position tracking
- Hybrid controller with hysteresis-based switching between swing-up and
  stabilisation
- Adjustable cart-position reference and actuator-force limit
- Separate display of commanded and applied force
- TOML configuration for simulation, telemetry, plant, controller, and actuator
  parameters
- Catch2 tests for the model, controllers, configuration parser, and validator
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

## Controllers

The runtime controller combines two control laws. Away from the upright
equilibrium, an energy-based controller pumps energy into the pendulum while
regulating the cart position. Near the upright equilibrium, an LQR
state-feedback controller stabilises the pole and tracks the cart-position
reference:

\[
F_{command} = -K (X - X_{reference}),
\qquad
X_{reference} = [x_{reference}, 0, 0, 0]^T.
\]

The hybrid controller switches to LQR only when the pole angle and angular
velocity are inside the capture region and the requested stabilising force has
sufficient actuator margin. Separate capture and release thresholds introduce
hysteresis and prevent rapid switching between the two modes.

The actuator limit is applied outside the controller:

\[
F_{applied} = clamp(F_{command}, -F_{max}, F_{max}).
\]

This distinction is shown in the UI because saturation changes the closed-loop
behaviour and limits the region in which the linear controller is reliable.

The notebook also includes a pole-placement design and the derivation of the
energy-based swing-up law. Pole placement and LQR produce the same stabilising
control-law structure; only the gain vector `K` changes.

## Configuration

Runtime parameters are stored in `config/default.toml`. The configuration
contains:

- simulation step;
- telemetry sampling step and history length;
- nonlinear plant parameters;
- LQR gains;
- nominal model and gains used by the swing-up controller;
- hybrid-controller capture and release thresholds;
- actuator-force limit.

Plant parameters and the nominal parameters used by the swing-up controller are
intentionally separate. This makes it possible to introduce a model mismatch
and study controller robustness without changing the implementation.

Angles in the configuration file are expressed in degrees when the key has the
`_deg` suffix. They are converted to radians while loading the configuration.
All other physical quantities use SI units.

The application validates required values, TOML types, physical constraints,
telemetry timing, and switching hysteresis before initialising the graphical
interface. Invalid configurations are reported on standard error and prevent
the application from starting.

## Requirements

- CMake 3.28 or newer
- A C++20 compiler
- GLFW
- OpenGL
- Eigen3
- Ninja (recommended)

The CMake configuration fetches Dear ImGui, ImPlot, Catch2, toml++, and
tl::expected automatically.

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

Run this command from the repository root because the application currently
loads `config/default.toml` using a relative path.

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
7. study the effect of different actuator-force limits;
8. derive the partial feedback linearisation and energy-based swing-up law.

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
  config.*           TOML parsing, decoding, and validation
  controller.*       Swing-up, LQR, and hybrid switching controllers
  signals_buffer.*   Plot telemetry ring buffer
  utils.*            Shared numerical utilities, including angle wrapping
  main.cpp           Application, UI, simulation loop, and actuator limit

config/
  default.toml       Default runtime configuration

tests/
  basic_test.cpp     Model and controller tests
  config_test.cpp    Configuration parser and validator tests

notebooks/
  cart_pole_analysis.ipynb
```

## Scope

The project intentionally keeps its architecture flat. Abstractions such as a
generic model, interchangeable integrators, controller hierarchies, observers,
or multithreading should be introduced only when a concrete requirement makes
them useful.
