# Cart-Pole Control Lab

An interactive cart-pole simulation and control laboratory written in Modern
C++. The project combines nonlinear simulation, control-system design, state
estimation, and real-time visualisation in a deliberately small codebase.

![Cart-pole simulation in action with live position, angle, and force plots](docs/cart-pole-demo.gif)

## Features

- Nonlinear point-mass cart-pole model with configurable fixed-step simulation
- Manual force input, play/pause, reset, and disturbances
- Energy-based swing-up and LQR upright stabilisation
- Hysteresis-based switching between the two controllers
- Force saturation with separate commanded and applied force
- Noisy position and angle measurements with a reproducible random seed
- Extended Kalman filter based on the nonlinear cart-pole model
- Swing-up, switching, and LQR feedback based only on the estimated state
- ImPlot views for states, measurements, estimates, energy, and control effort
- Online RMSE statistics for the state estimate
- TOML configuration with parsing and validation
- Catch2 tests for the model, controllers, sensor, EKF, statistics,
  configuration, and telemetry buffer sizing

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

- **SwingUp** uses an energy-based control law driven by the estimated state.
- **Stabilize** uses an LQR controller driven by the estimated state.

The hybrid controller enters `Stabilize` only when angle, angular velocity, and
available actuator margin satisfy the capture conditions. Separate release
thresholds provide hysteresis. Mode selection also uses the estimated state, so
the controller has no access to the simulated ground truth.

The sensor measures only cart position and pole angle. A discrete-time Extended
Kalman Filter combines these measurements with the nonlinear cart-pole model to
estimate position, angle, and both velocities throughout the motion. The UI
shows real, measured, and estimated signals together with their RMSE.

## Configuration

Runtime settings are stored in [`config/default.toml`](config/default.toml):

- simulation and telemetry timing;
- plant parameters and initial state;
- sensor noise and random seed;
- LQR, swing-up, and switching parameters;
- actuator-force limit;
- EKF sample time and nominal model parameters;
- process and measurement covariance matrices `Q` and `R`;
- initial EKF state and covariance `P0`.

Plant, swing-up, and EKF model parameters are intentionally separate so that
model mismatch can be tested. Keys ending in `_deg` are converted to radians;
other physical quantities use SI units. The EKF sample time must match the
simulation step. Numeric values, physical parameters, covariance matrices,
timing, and telemetry buffer size are validated before the graphical interface
is initialised; invalid or missing values are reported on standard error.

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
- model discretisation and linear-observer design;
- discrete-time EKF derivation, Jacobians, and covariance propagation.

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
  observer.*                 State observers and runtime EKF
  config.*                   TOML parsing and validation
  signals_buffer.*           Telemetry ring buffer
  statistics.*               Online RMSE calculation
  utils.*                    Numerical utilities and telemetry buffer sizing
  main.cpp                   Simulation loop and UI

tests/
  basic_test.cpp             Model, controller, and statistics tests
  observer_test.cpp          Sensor and state-estimator tests
  config_test.cpp            Configuration tests
  utils_test.cpp             Telemetry buffer sizing tests
```

The architecture intentionally remains specific to the cart-pole. New
abstractions are introduced only when required by a concrete feature.
