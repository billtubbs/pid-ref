# C++ PID Controller Implementation

C++ implementation of the reference PID controller defined by
Sundström, Hägglund, Bauer, Eker, and Soltesz (2024) [[1]](#reference).
It has the same structure as the [Python implementation](../python), is
tested against the same I/O data, and is written in portable C++11, so it
can be used both on desktop systems and on embedded targets such as
microcontrollers (see [Portability](#portability)).

For a description of the algorithm and its features, the nomenclature,
the behaviour with NaN inputs and the conformance tests, see the
[main README](../README.md).

## Files

- `pid.h` / `pid.cpp` - `PIDController` class
- `measurement_filter.h` / `measurement_filter.cpp` - `MeasurementFilter` class
- `anti_windup.h` / `anti_windup.cpp` - Anti-windup logic (`anti_windup`, `WindupMode`)
- `zoh_pid.h` / `zoh_pid.cpp` - Zero-order hold discretization (`zoh_Fy`)
- `COMPARISON.md` - Comparison with other C++ PID implementations

## Installation

There is nothing to install: add the `.h` and `.cpp` files to your
project and compile them with it, for example:

```bash
g++ -std=c++11 -o my_program \
    zoh_pid.cpp \
    anti_windup.cpp \
    measurement_filter.cpp \
    pid.cpp \
    my_program.cpp
```

The only dependency is the C standard math library header `<math.h>`.

## Usage Example

```cpp
#include "pid.h"

// Create PI controller (no derivative)
PIDController controller(0.5, 0.1, 0.0, 10.0, -10.0, 10.0);

// In control loop
double r = 1.0;   // Setpoint
double y = 0.5;   // Measurement
double Tx = 1.0;  // Normalized execution period

// Arguments: r, y, uff, uman, utrack, Tx, track, auto_mode
double u = controller(r, y, 0.0, 0.0, 0.0, Tx, false, true);

// With anti-windup when the actuator is at its upper limit
u = controller(r, y, 0.0, 0.0, 0.0, Tx, false, true, WindupMode::UPPER);
```

C++ has no keyword arguments, so the optional arguments must be given in
order (see the [API Reference](#api-reference)). This implementation has
no runtime loop; see `run.py` in the Python implementation for the
reference's loop.

## Portability

The code uses only the C++11 core language and `<math.h>`. It does not
use the C++ standard library (STL), dynamic memory allocation, exceptions
or global state. This makes it usable on toolchains without a full C++
standard library, such as those for some microcontrollers.

Where the standard library would normally be used, the code uses
equivalent expressions. For example, saturation is written as plain
comparisons that behave exactly like `std::max(std::min(u, umax), umin)`,
including for NaN inputs.

**Microcontrollers:** to use the code in an Arduino sketch or a similar
embedded project, copy the `.h` and `.cpp` files into the project folder.
On 8-bit AVR boards (e.g. Arduino Uno R3), `double` is only 32 bits (the
same as `float`), so results differ from the test data at about the 1e-7
level. The code has not yet been tested on microcontroller hardware.

## API Reference

```cpp
PIDController(
    double kp,                  // Proportional gain
    double ki,                  // Integral gain
    double kd,                  // Derivative gain
    double TfTs = 10.0,         // Filter time constant ratio
    double umin = -INFINITY,    // Minimum control signal
    double umax = INFINITY,     // Maximum control signal
    double u0 = 0.0,            // Bias term for P/PD control
    double b = 1.0              // Setpoint weight
);

double operator()(              // Returns the control signal u
    double r,                   // Setpoint
    double y,                   // Measurement
    double uff = 0.0,           // Feedforward signal
    double uman = 0.0,          // Manual mode signal
    double utrack = 0.0,        // Tracking signal
    double Tx = 1.0,            // Normalized execution period
    bool track = false,         // Tracking mode flag
    bool auto_mode = true,      // Automatic mode flag
    WindupMode windup = WindupMode::NONE  // NONE, UPPER, LOWER or BOTH
);

void reset();                   // Reset all states to zero
```

## Comparison with Other Implementations

See [COMPARISON.md](COMPARISON.md) for how this implementation compares
with other C++ PID implementations, including the widely used Arduino PID
Library.

## Running the Tests

The tests use the Catch2 v2 single-header file (see
[tests/CPP_SETUP.md](../tests/CPP_SETUP.md)). From the `tests` directory:

```bash
make test             # Build and run the tests
make check-portable   # Check the sources compile without the C++ standard library
```

## Reference

[1] E. Sundström, T. Hägglund, M. Bauer, J. Eker, K. Soltesz,
"Reference Implementation of the PID Controller,"
*IFAC-PapersOnLine*, Volume 58, Issue 7, 2024, Pages 370-375,
<https://doi.org/10.1016/j.ifacol.2024.08.090>
