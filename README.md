# Cart-Pole Control Lab

An interactive cart-pole simulation and control laboratory written in Modern
C++. The project combines nonlinear simulation, control-system design, state
estimation, and real-time visualisation in a deliberately small codebase.

## Features

- Nonlinear point-mass cart-pole model with configurable fixed-step simulation
- Manual force input, play/pause, reset, and disturbances
- Energy-based swing-up and LQR upright stabilisation
- Hysteresis-based switching between the two controllers
- Force saturation with separate commanded and applied force
- Noisy position and angle measurements with a reproducible random seed
- Discrete linear observer for estimating cart and pole velocities
- LQR feedback based on the estimated state
- ImPlot views for states, measurements, estimates, energy, and control effort
- Online RMSE statistics for the state estimate
- TOML configuration with parsing and validation
- Catch2 tests for the model, controllers, sensor, observer, statistics, and
  configuration

## Model conventions

The state is `[x, x_dot, theta, theta_dot]`:

- positive `x` and force point to the right;
- `theta = 0` is the upright equilibrium;
- positive `theta` is counter-clockwise;
- `theta = pi` is the hanging equilibrium.

The model includes cart mass, pole point mass, pivot-to-mass distance, gravity,
and viscous cart damping.

## Control and estimation

The runtime controller has two modes:

- **SwingUp** uses the nonlinear simulated state and an energy-based control law.
- **Stabilize** uses an LQR controller driven by the observer state estimate.

The hybrid controller enters `Stabilize` only when angle, angular velocity, and
available actuator margin satisfy the capture conditions. Separate release
thresholds provide hysteresis.

The sensor measures only cart position and pole angle. A discrete linear
observer estimates the complete state near the upright equilibrium. The UI
shows real, measured, and estimated signals together with their RMSE.

## Configuration

Runtime settings are stored in [`config/default.toml`](config/default.toml):

- simulation and telemetry timing;
- plant parameters and initial state;
- sensor noise and random seed;
- LQR, swing-up, and switching parameters;
- actuator-force limit;
- discrete observer matrices, sample time, and initial state.

Plant parameters and the nominal swing-up model are intentionally separate so
that model mismatch can be tested. Keys ending in `_deg` are converted to
radians; other physical quantities use SI units. The observer sample time must
match the simulation step.

The application validates the configuration before initialising the graphical
interface and reports invalid or missing values on standard error.

## Build and run

Requirements:

- CMake 3.28 or newer
- C++20 compiler
- GLFW, OpenGL, and Eigen3
- Ninja (recommended)

CMake fetches Dear ImGui, ImPlot, Catch2, toml++, and tl::expected.

```sh
cmake -S . -B build -G Ninja
cmake --build build
./build/pendulum_app
```

Run the application from the repository root because the default configuration
path is currently relative to it.

Run the tests with:

```sh
ctest --test-dir build --output-on-failure
```

## Notebook

[`notebooks/cart_pole_analysis.ipynb`](notebooks/cart_pole_analysis.ipynb)
contains the mathematical workflow used by the C++ implementation:

- nonlinear model derivation and linearisation;
- controllability and observability analysis;
- pole-placement and LQR design;
- actuator-saturation studies;
- partial feedback linearisation and energy-based swing-up;
- model discretisation and linear-observer design.

The Python environment is managed with `uv`:

```sh
uv sync
uv run jupyter lab
```

## Project layout

```text
config/default.toml          Runtime configuration
notebooks/cart_pole_analysis.ipynb

src/
  cart_pole.*                Plant and sensor models
  controller.*               Swing-up, LQR, and switching logic
  observer.*                 Discrete linear state observer
  config.*                   TOML parsing and validation
  signals_buffer.*           Telemetry ring buffer
  statistics.*               Online RMSE calculation
  utils.*                    Numerical utilities
  main.cpp                   Simulation loop and UI

tests/
  basic_test.cpp             Model, controller, and statistics tests
  observer_test.cpp          Sensor and observer tests
  config_test.cpp            Configuration tests
```

The architecture intentionally remains specific to the cart-pole. New
abstractions are introduced only when required by a concrete feature.
