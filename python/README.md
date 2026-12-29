# Python PID Controller Implementation

Python implementation of the reference PID controller defined by
Sundström, Hägglund, Bauer, Eker, and Soltesz (2024) [[1]](#reference).
This is the main implementation in the
[pid-ref](https://github.com/billtubbs/pid-ref) repository, which also
has C++ and Julia versions.

For a description of the algorithm and its features, the nomenclature,
the behaviour with NaN inputs and the conformance tests, see the
[main README](https://github.com/billtubbs/pid-ref#readme).

## Files

- `src/python_pid/pid.py` - `PIDController` and the pure function `pid_update`
- `src/python_pid/measurement_filter.py` - `MeasurementFilter` and the pure function `filter_update`
- `src/python_pid/anti_windup.py` - Anti-windup logic (`anti_windup`, `WindupMode`)
- `src/python_pid/conversion.py` - Conversion of continuous-time gains (`discrete_gains`)
- `src/python_pid/zoh_pid.py` - Zero-order hold discretization (`zoh_Fy`)
- `src/python_pid/run.py` - Real-time execution loop (`PIDRuntime`)
- `COMPARISON.md` - Comparison with other Python PID implementations

## Installation

```bash
pip install "git+https://github.com/billtubbs/pid-ref.git#subdirectory=python"
```

Or, from the root of a local clone of the repository:

```bash
pip install -e python
```

The package has no dependencies outside the Python standard library.

## Usage Example

```python
from python_pid import PIDController

# Create PI controller (no derivative)
controller = PIDController(kp=0.5, ki=0.1, kd=0.0, TfTs=10.0,
                           umin=-10.0, umax=10.0)

# In control loop
r = 1.0   # Setpoint
y = 0.5   # Measurement
Tx = 1.0  # Normalized execution period

u = controller(r, y, Tx=Tx, auto=True)

# With anti-windup when the actuator is at its upper limit
u = controller(r, y, Tx=Tx, windup="upper")
```

The gains `ki` and `kd` and the filter time constant `TfTs` are per
nominal sample period. To create a controller from continuous-time
gains instead (here K = 0.5, Ti = 20 s, sample period 0.1 s and
filter time constant 0.2 s):

```python
controller = PIDController.from_continuous(
    kp=0.5, ki=0.5 / 20, kd=0.0, Ts=0.1, Tf=0.2, umin=-10.0, umax=10.0
)
```

See the Control Law section of the
[main README](https://github.com/billtubbs/pid-ref#control-law).

## Runtime Environment

`PIDRuntime` implements the reference's real-time loop. Subclass it and
override the signal I/O methods to connect it to your system:

```python
from python_pid import PIDRuntime

class MyRuntime(PIDRuntime):
    def get_r(self):
        return read_setpoint()

    def get_y(self):
        return read_sensor()

    def set_u(self, u):
        write_actuator(u)

runtime = MyRuntime(controller, Ts=0.1)
runtime.run()  # Runs until runtime.stop = True
```

## Comparison with Other Implementations

See [COMPARISON.md](COMPARISON.md) for how this implementation compares
with other Python PID implementations.

## Running the Tests

From the repository root:

```bash
pip install -r python/requirements-dev.txt
pytest tests
```

## Reference

[1] E. Sundström, T. Hägglund, M. Bauer, J. Eker, K. Soltesz,
"Reference Implementation of the PID Controller,"
*IFAC-PapersOnLine*, Volume 58, Issue 7, 2024, Pages 370-375,
<https://doi.org/10.1016/j.ifacol.2024.08.090>
