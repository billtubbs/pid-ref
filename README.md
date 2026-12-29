# PID Controller Reference Implementation

Simple, real-time executable Python implementation of the standard PID ([proportional-integral-derivative](https://en.wikipedia.org/wiki/Proportional–integral–derivative_controller)) controller defined by Sundström, Hägglund, Bauer, Eker, and Soltesz in 2024[[1]](#reference).  Since they defined the reference implementation using pseudo-code, it is not directly executable with any language compiler.

The purpose of this repository is to demonstrate a working implementation that could serve as a comparable test for other implementations.

## Features

The reference PID implementation by Sundström et al. includes the following features:

1. **Incremental Form**: Computes changes in control signal rather than absolute values, providing natural anti-windup prevention
2. **Measurement Filtering**: Incorporates a second-order low pass filter to reduce measurement noise
3. **Adaptive Timing**: Handles real-time variations in sampling period
4. **Mode Switching**: Supports automatic/manual mode switching and tracking mode with bumpless transfer
5. **Proper Initialization**: Manages state initialization for different controller types (P, PD, PID)


## Reference Implementation Files

The reference implementation pseudo-code was published by Sundström et al. in their paper [[1]](#reference) and also in the following GitHub repository.

**Source**: https://github.com/copybit/pid

I include forked copies of this pseudo-code here for reference in the subdirectory [ref_txt](ref_txt).

### [pid.txt](ref_txt/pid.txt)
The main PID controller implementation. This file contains the core control algorithm that:
- Accepts reference signal (r), measurement (y), feedforward signal (uff), manual control signal (uman), and tracking signal (utrack)
- Implements the incremental form by computing control signal increments (Dup, Dui, Dud, Duff) rather than absolute values
- Handles automatic/manual mode switching and tracking mode for bumpless transfer
- Applies setpoint weighting (parameter b) to the proportional term
- Integrates the measurement filter Fy for derivative filtering
- Includes control signal saturation (umin, umax)
- Manages state initialization for P, PD, and PID modes

### [anti_windup.txt](ref_txt/anti_windup.txt)
Anti-windup logic for the integral term. This function prevents the integrator from accumulating error when the control signal is saturated by:
- Detecting when saturation occurs (upper, lower, or both limits)
- Preventing further integration in the direction of saturation
- Accepting the integral increment (Dui) and windup status as inputs
- Returning a modified integral increment that respects saturation constraints

### [Fy.txt](ref_txt/Fy.txt)
Measurement filter implementation. This file provides a second-order filter for:
- Filtering the process measurement (y) to obtain filtered output (yf)
- Computing the filtered derivative (dyf) for the D-term
- Automatically re-discretizing filter parameters when execution period (Tx) changes
- Using a state-space representation (a11, a12, a21, a22, b1, b2) for numerical stability

### [zoh_pid.txt](ref_txt/zoh_pid.txt)
Zero-order hold (ZOH) discretization for the measurement filter. This function:
- Computes the discrete-time filter parameters using exact ZOH discretization
- Accepts the filter time constant ratio (TfTs) and execution period (Tx)
- Returns the six state-space matrix coefficients (a11, a12, a21, a22, b1, b2)
- Ensures accurate filter behavior across different sample times

### [run.txt](ref_txt/run.txt)
Runtime execution loop. This file demonstrates how to integrate the PID controller into a control system by:
- Running the controller at a specified sample time (Ts)
- Reading signals from the runtime environment (setpoint, measurement, feedforward, etc.)
- Computing the actual execution period (Tx) to handle timing variations
- Calling the PID controller update function
- Implementing a sleep mechanism to maintain the desired sample rate

## Installation

To install the Python implementation:

```bash
pip install "git+https://github.com/billtubbs/pid-ref.git#subdirectory=python"
```

Or, if you have cloned this repository locally, from the repository
root:

```bash
pip install -e python
```

To run the tests, also install the development dependencies:

```bash
pip install -r python/requirements-dev.txt
pytest tests
```

The tests can be run from any folder, for example `pytest` from inside
`python`.

## Python Implementation Usage Example

This example demonstrates how to initialize a PI controller and set up
a runtime environment.

### Basic PI Controller

```python
from python_pid import PIDController, PIDRuntime

# Initialize PI controller
kp = 0.5      # Proportional gain
ki = 0.1      # Integral gain (per sample period, see Control Law)
kd = 0.0      # No derivative (PI controller)
TfTs = 10.0   # Filter time constant expressed as number of sample periods

controller = PIDController(kp=kp, ki=ki, kd=kd, TfTs=TfTs)
```

### Runtime Environment

```python
# Set up runtime
Ts = 0.1  # Sample time: 100 ms
runtime = PIDRuntime(controller, Ts=Ts)

# Override these methods to connect to your system
class MyRuntime(PIDRuntime):
    def get_r(self):
        # Read setpoint from your system
        return read_setpoint()

    def get_y(self):
        # Read measurement from your system
        return read_sensor()

    def set_u(self, u):
        # Send control signal to actuator
        write_actuator(u)

# Run the control loop
my_runtime = MyRuntime(controller, Ts=0.1)
my_runtime.run()  # Runs until my_runtime.stop = True
```

### Simple Single-Step Usage

```python
# For direct implementation without the runtime helper
r = 1.0   # Setpoint
y = 0.5   # Measurement
Tx = 1.0  # Normalized execution period

u = controller(r, y, Tx=Tx, auto=True)
```

## Control Law

The textbook PID controller in the parallel parametrization is
(Sundström et al., 2024, Eq. 1)

```math
u(t) = K \left( e(t) + \frac{1}{T_i} \int_0^t e(\tau)\, d\tau + T_d \frac{de(t)}{dt} \right),
```

where $e = r - y$. The reference implementation uses the linear
parametrization (Eq. 3)

```math
u(t) = k_p e(t) + k_i \int_0^t e(\tau)\, d\tau + k_d \frac{de(t)}{dt},
```

with $k_p = K$, $k_i = K / T_i$ and $k_d = K T_d$ (Eq. 4). The series
form is not used: convert series-form tunings to the parallel form
first.

### What the implementation computes

With the setpoint weight $b$ (section 3.3), the derivative on the
measurement only (section 3.2) and the measurement filter (section 3.4),
the continuous-time controller that the implementation approximates is

```math
u(t) = k_p \big( b\, r(t) - y_f(t) \big)
     + k_i \int_0^t \big( r(\tau) - y_f(\tau) \big)\, d\tau
     - k_d \frac{dy_f(t)}{dt},
\qquad
Y_f(s) = \frac{1}{(T_f s + 1)^2}\, Y(s).
```

Note that the filtered measurement $y_f$ is used in all three terms,
not only the derivative term.

### Gains are in units of the sample period

Internally, time is scaled so that the nominal sample period is
$T_s = 1$ (section 3.5). The gains `ki` and `kd` passed to the
controller, and the filter time constant `TfTs`, are therefore in this
scaled time, not in seconds (or whatever time unit $K$, $T_i$, $T_d$ and
$T_f$ are in):

| Parameter | From the parallel form | From the linear form (Eq. 3) |
| --------- | ---------------------- | ---------------------------- |
| `kp` | $K$ | $k_p$ |
| `ki` | $K\, T_s / T_i$ | $k_i T_s$ |
| `kd` | $K\, T_d / T_s$ | $k_d / T_s$ |
| `TfTs` | $T_f / T_s$ | $T_f / T_s$ |

This follows from the code: the integral increment is
`ki * (r - yf) * Tx`, where `Tx` is the actual execution period divided
by $T_s$, and `dyf` is the rate of change of $y_f$ per sample period.

For example, a PI controller with $K = 0.5$, $T_i = 20$ s and
$T_s = 0.1$ s has `kp = 0.5` and `ki = 0.5 * 0.1 / 20 = 0.0025`.

In Python, `discrete_gains` does this conversion, and
`PIDController.from_continuous` creates a controller from the
continuous-time gains of the linear form (Eq. 3):

```python
from python_pid import PIDController

K, Ti, Ts, Tf = 0.5, 20.0, 0.1, 0.2  # PI controller, times in seconds
controller = PIDController.from_continuous(
    kp=K, ki=K / Ti, kd=0.0, Ts=Ts, Tf=Tf, umin=-10.0, umax=10.0
)
```

The linear form covers controllers without proportional action (pure
integral control, `kp = 0`), which the parallel form cannot. Note that
`ki = 0` selects P or PD control with the bias `u0`.

Tuning rules usually assume no measurement filter. The filter adds lag
to the loop (roughly a delay of $2 T_f$), so choose $T_f$ small compared
with the closed-loop time constant, or include it in the process model
used for tuning.

## Nomenclature

See [[1]](#reference) for details.

| Variable | Function | Explanation | Paper Section |
|----------|----------|-------------|---------------|
| `a11`, `a12`, `a21`, `a22` | `zoh_Fy`, `Fy` | Discrete-time measurement filter system matrix elements | 3.4 |
| `auto` | `PID` | Boolean flag set to true in auto mode; false in manual mode | 3.6 |
| `b` | `PID` | Setpoint weight | 3.3 |
| `b1`, `b2` | `zoh_Fy`, `Fy` | Discrete-time measurement filter input matrix elements | 3.4 |
| `Du` | `PID` | Control signal increment | 3.1 |
| `Duff` | `PID` | Feed-forward control signal increment | 3.1 |
| `Dup`, `Dui`, `Dud` | `PID` | Control signal term increments (P, I, D) | 3.1 |
| `dyf` | `Fy`, `PID` | Filtered measurement derivative | 3.4 |
| `h1`, `h2`, `h3`, `h4` | `zoh_Fy` | Help variables to encode measurement filter discretization | 3.4 |
| `kp`, `ki`, `kd` | `PID` | Linear form controller gains (proportional, integral, derivative) | 3.1 |
| `r` | `PID` | Setpoint (reference) | 3.3 |
| `stop` | `run` | Boolean flag to stop execution | - |
| `t0`, `t`, `t_old` | `run` | Wall time stamps: at beginning of run function; before PID update; before previous PID update | 3.5 |
| `TfTs` | `Fy`, `zoh_Fy` | Number of filter time constants per nominal sampling period: Tf/Ts | 3.5 |
| `track` | `PID` | Boolean flag indicating tracking mode | - |
| `Ts` | `run` | Nominal PID sampling time | 3.5 |
| `Tx` | `PID`, `Fy`, `zoh_Fy` | Scale factor that relates nominal update period to actual: Tx*Ts | 3.5 |
| `Tx_old` | `Fy` | Previous value of Tx | 3.5 |
| `u` | `PID` | Control signal | 3.1 |
| `u0` | `PID` | Bias term in P and PD control | 3.3 |
| `uff` | `PID` | Feedforward control signal | 3.1 |
| `uff_old` | `PID` | Previous feed-forward control signal | 3.1 |
| `uman` | `PID` | Manual control signal | 3.6 |
| `umin`, `umax` | `PID` | Control signal saturation limits | 3.7 |
| `up_old`, `ud_old` | `PID` | P- and D-values from last iteration | 3.1 |
| `utrack` | `PID` | Tracking signal | - |
| `u_old` | `PID` | Previous control signal (state in the controller) | 3.1 |
| `windup` | `anti_windup`, `PID` | Externally generated windup flag | 3.7 |
| `y` | `PID`, `Fy` | Measurement signal | 3.4 |
| `yf` | `Fy`, `PID` | Filtered measurement signal | 3.4 |
| `yf1` | `Fy` | Help variable in the filter update function | 3.4 |

## Other Language Implementations

The Python implementation is the main focus of this repository. However,
there are also C++ and Julia implementations of the same algorithm, with the
same structure as the Python one and they are tested against the same I/O data
in [tests](tests), so all three give the same outputs.

- **C++** ([cpp](cpp)): Portable C++11 with no external dependencies
  and no use of the C++ standard library, so it can also be used on
  microcontrollers such as Arduino boards. See the
  [C++ README](cpp/README.md) for usage and
  [tests/CPP_SETUP.md](tests/CPP_SETUP.md) for running the tests.
- **Julia** ([julia](julia)): A Julia package, `PIDRef`. See the
  [Julia README](julia/README.md) for usage and for running the
  tests.

## NaN Inputs

The reference implementation does not specify what happens when an input
is NaN (not a number), for example after a sensor fault. All
implementations in this repository follow the reference pseudo-code as
written, with standard floating-point arithmetic:

- If an input that the output depends on is NaN, the output in that step
  is NaN. In automatic mode, these inputs are `r`, `y`, `uff` and `Tx`,
  plus `utrack` in tracking mode. In manual mode, only `uman`.
- A NaN input can also corrupt the controller's internal state, even when
  it doesn't affect that step's output (e.g. a NaN measurement in manual
  mode enters the filter state). In practice, a single NaN measurement
  makes all later outputs NaN, even after valid measurements return.
  Tracking mode does not clear the filter state.
- After a NaN input, call `reset()` (`reset!` in Julia) before using the
  controller again. `reset()` restarts the filter from zero, so expect a
  transient in the P- and D-terms, as at startup.

The behaviour after a NaN input, other than `reset()`, is not part of this
contract. The controller does not detect or handle faulty inputs itself:
check inputs before calling the controller, and check its output before
sending it to an actuator. How to respond to a fault (for example, holding
the last output or switching to manual mode) is left to the user, as is
the rest of the runtime environment in the reference (Sundström et al.,
2024, section 3.8).

## Testing

The [tests](tests) directory contains a set of conformance tests: input
sequences and the expected control signal outputs of the reference
algorithm, which any implementation should reproduce.

- [tests/test_cases.yaml](tests/test_cases.yaml) defines the controller
  configurations (`kp`, `ki`, `kd`, `umin`, `umax`) and the test cases.
  These cover P, PI and PID control, irregular execution periods (`Tx`),
  saturation, auto/manual switching and tracking mode.
- [tests/data](tests/data) holds one CSV file per test case, with one row
  per time step: the inputs `r`, `y`, `uff`, `uman`, `utrack`, `Tx`,
  `auto`, `track` and the expected output `u`.

Each implementation runs the controller on each row in turn and checks
that its output matches `u` within a relative tolerance of 1e-10 and an
absolute tolerance of 1e-12.

### Running the tests

From the repository root:

| Language | Setup | Run |
| -------- | ----- | --- |
| Python | `pip install -e python` and `pip install -r python/requirements-dev.txt` | `pytest tests` |
| C++ | Download `catch.hpp` into `tests/` (see [tests/CPP_SETUP.md](tests/CPP_SETUP.md)) | `cd tests && make test` |
| Julia | None (the test dependency installs on the first run) | `julia --project=julia -e 'using Pkg; Pkg.test()'` |

Each implementation also has unit tests of the [NaN behaviour](#nan-inputs)
described above. The Python version also has closed-loop tests with
simulated plants. See
the [tests README](tests/README.md) for details, including how to add
test cases and regenerate the data.

### Testing another implementation

To check an implementation outside this repository, read the CSV files
in [tests/data](tests/data) and compare its outputs with the `u` column.
For the outputs to match, the controller must start in the same state as
these implementations:

- Parameters not in `test_cases.yaml` take their default values:
  `TfTs = 10`, `u0 = 0`, `b = 1`, and the anti-windup flag `windup` is
  off (no limit active).
- All signal states start at zero: `u_old`, `up_old`, `ud_old`, `uff_old`,
  and the filter states `yf` and `dyf`.
- The measurement filter is discretized on the first call, using that
  step's `Tx`.

The NaN behaviour is not covered by the CSV files. To check it, see the
NaN tests in [tests/test_python_pid.py](tests/test_python_pid.py).

## Known Issues

- [ ] **TODO: Derivative increment divided by `Tx`.** In the reference
  pseudo-code ([ref_txt/pid.txt](ref_txt/pid.txt), line 33) and in all
  three implementations here, the derivative increment is

  ```
  Dud = (-kd*dyf - ud_old)/Tx
  ```

  This looks inconsistent with the rest of the reference:

  - Eq. 2 sums the increments of the controller's parts:

    ```math
    u(t) = u(t - T_s) + \Delta u_p + \Delta u_i + \Delta u_d + \Delta u_{ff}
    ```

    For `u` to equal the sum of the parts, each increment must be the
    change in its part since the last update. The paper gives no equation for
    $\Delta u_d$, only line 33.
  - The derivative part is $u_d = -k_d \dot{y}_f$ (`ud_old = -kd*dyf`,
    line 50, with the derivative on the measurement of section 3.2), so
    its increment is `-kd*dyf - ud_old`. The proportional increment
    (line 30) is computed this way, without `Tx`.
  - `dyf` is a state of the measurement filter, which is re-discretized
    with the actual `Tx` (`zoh_Fy(TfTs, Tx)`). It is already the rate of
    change per nominal sample period, so the derivative part needs no
    further scaling by `Tx`. Only the integral increment should depend
    on `Tx` directly (`ki*(r - yf)*Tx`, the rectangle approximation of
    the integral over the actual period).

  Fig. 1 of the paper also shows `Tx` as an input to the D block (as
  well as to the filter and the I block, but not the P block), so the
  division appears to be intended, not a typo on line 33. A D block
  would need `Tx` if it computed the derivative by finite difference,
  e.g. `-kd*(yf - yf_old)/Tx`; possibly an earlier design did this and
  the division remained after switching to the filter state `dyf`. This
  is a guess: the paper does not explain it.

  With a constant `Tx != 1`, the derivative contribution to `u` settles
  at `-kd*dyf/Tx` instead of `-kd*dyf`: for example, with `kd = 1`,
  `kp = 0` and `dyf` stepping from 0 to 1, `u` settles at -0.5 with
  `Tx = 2` and -2.0 with `Tx = 0.5`, instead of -1.0. When `Tx` varies,
  the error accumulates in `u`. Behaviour at the nominal period
  (`Tx = 1`) is not affected.

  To do: check whether the upstream repository
  ([copybit/pid](https://github.com/copybit/pid)) has fixed or discussed
  this, and if not, ask the authors there, e.g.: "Fig. 1 and line 33
  divide the D increment by Tx. Since dyf comes from a filter
  re-discretized for Tx, isn't the derivative term then scaled by 1/Tx?
  With constant Tx = 2, it settles at -kd*dyf/2." If it is a bug, fix
  it in the Python, C++ and Julia implementations (Python
  [pid.py](python/src/python_pid/pid.py), C++ [pid.cpp](cpp/pid.cpp),
  Julia [pid.jl](julia/src/pid.jl)) and regenerate the conformance test
  data, since the test case `PID_step_irregular_time` (a PID with
  irregular `Tx`) encodes the current behaviour.

## Reference

[1] E. Sundström, T. Hägglund, M. Bauer, J. Eker, K. Soltesz,
"Reference Implementation of the PID Controller,"
*IFAC-PapersOnLine*, Volume 58, Issue 7, 2024, Pages 370-375,
ISSN 2405-8963,
[https://doi.org/10.1016/j.ifacol.2024.08.090](https://doi.org/10.1016/j.ifacol.2024.08.090)

**GitHub Repository**: https://github.com/copybit/pid
