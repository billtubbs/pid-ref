## C++ PID Controller Implementation

C++ implementation of the standard PID controller based on the reference by Sundström et al. (2024) [[1]](#reference). It is written in portable C++11, so it can be used both on desktop and server systems and on embedded targets such as microcontrollers (see [Portability](#portability)).

### Features

- **Incremental Form**: Computes changes in control signal for natural anti-windup
- **Measurement Filtering**: Second-order low-pass filter for derivative computation
- **Adaptive Timing**: Handles real-time variations in sampling period
- **Mode Switching**: Automatic/manual mode and tracking mode with bumpless transfer

### Files

- `pid.h` / `pid.cpp` - Main PID controller class
- `measurement_filter.h` / `measurement_filter.cpp` - Second-order measurement filter
- `anti_windup.h` / `anti_windup.cpp` - Anti-windup logic
- `zoh_pid.h` / `zoh_pid.cpp` - Zero-order hold discretization

### Usage Example

```cpp
#include "pid.h"

// Create PI controller (no derivative)
double kp = 0.5;      // Proportional gain
double ki = 0.1;      // Integral gain
double kd = 0.0;      // No derivative (PI controller)
double TfTs = 10.0;   // Filter time constant ratio

PIDController controller(kp, ki, kd, TfTs);

// In control loop
double r = 1.0;   // Setpoint
double y = 0.5;   // Measurement
double Tx = 1.0;  // Normalized execution period

double u = controller(r, y, 0.0, 0.0, 0.0, Tx, false, true);
```

### Compilation

**Standard C++:**
```bash
g++ -std=c++11 -o pid_test \
    zoh_pid.cpp \
    anti_windup.cpp \
    measurement_filter.cpp \
    pid.cpp \
    your_test.cpp
```

### Dependencies

- C++11 or later
- The C standard math library header `<math.h>` (for `exp`, `INFINITY`
  and `NAN`)
- No external dependencies

### Portability

The code uses only the C++11 core language and `<math.h>`. It does not
use the C++ standard library (STL), dynamic memory allocation, exceptions
or global state. This makes it usable on toolchains without a full C++
standard library, such as those for some microcontrollers.

Where the standard library would normally be used, the code uses
equivalent expressions. For example, saturation is written as plain
comparisons that behave exactly like `std::max(std::min(u, umax), umin)`,
including passing a NaN through (see [NaN inputs](#nan-inputs)).

To check that the sources still compile without the C++ standard
library, run from the `tests` directory:

```bash
make check-portable
```

**Microcontrollers:** to use the code in an Arduino sketch or a similar
embedded project, copy the `.h` and `.cpp` files into the project folder.
On 8-bit AVR boards (e.g. Arduino Uno R3), `double` is only 32 bits (the
same as `float`), so results differ from the test data at about the 1e-7
level. The code has not yet been tested on microcontroller hardware.

### NaN Inputs

The reference implementation does not specify how NaN inputs are handled.
This implementation follows the reference pseudo-code as written: if an
input that the output depends on is NaN, the output is NaN, and the
controller's internal state may be corrupted. Call `reset()` before using
the controller again after a NaN input. Check inputs before calling the
controller, and check its output before sending it to an actuator. See
the main [README](../README.md#nan-inputs) for details.

### API Reference

#### PIDController Class

**Constructor:**
```cpp
PIDController(
    double kp,     // Proportional gain (required)
    double ki,     // Integral gain (required)
    double kd,     // Derivative gain (required)
    double TfTs = 10.0,        // Filter time constant ratio
    double umin = -infinity,   // Minimum control signal
    double umax = +infinity,   // Maximum control signal
    double u0 = 0.0,          // Bias term for P/PD control
    double b = 1.0            // Setpoint weight
);
```

**Compute Control Signal:**
```cpp
double operator()(
    double r,                          // Setpoint (required)
    double y,                          // Measurement (required)
    double uff = 0.0,                  // Feedforward signal
    double uman = 0.0,                 // Manual mode signal
    double utrack = 0.0,               // Tracking signal
    double Tx = 1.0,                   // Execution period
    bool track = false,                // Tracking mode flag
    bool auto_mode = true,             // Automatic mode flag
    WindupMode windup = WindupMode::NONE  // Windup status
);
```

**Reset Controller:**
```cpp
void reset();  // Reset all states to zero
```

#### WindupMode Enum

```cpp
enum class WindupMode {
    NONE,   // No saturation
    UPPER,  // Upper limit saturated
    LOWER,  // Lower limit saturated
    BOTH    // Both limits saturated
};
```

### Reference

[1] E. Sundström, T. Hägglund, M. Bauer, J. Eker, K. Soltesz,
"Reference Implementation of the PID Controller,"
*IFAC-PapersOnLine*, Volume 58, Issue 7, 2024, Pages 370-375,
ISSN 2405-8963,
[https://doi.org/10.1016/j.ifacol.2024.08.090](https://doi.org/10.1016/j.ifacol.2024.08.090)
