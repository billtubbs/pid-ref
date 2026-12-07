# Comparison with Other C++ PID Implementations

This note compares the C++ implementation in this repository, which
follows the reference algorithm of Sundström et al. (2024) [[1]](#reference),
with other publicly available C++ PID implementations, currently the
Arduino PID Library by Brett Beauregard. For Python implementations, see
[python/COMPARISON.md](../python/COMPARISON.md).

This comparison was made by Claude Opus 5.5 (an AI model by Anthropic),
working with the repository owner, on 7 December 2026, by reviewing the
library's source code and running it on inputs from this repository's
conformance tests. It describes the version stated below.

## Arduino PID Library (Brett Beauregard)

- **Repository:** <https://github.com/br3ttb/Arduino-PID-Library> (MIT
  licence), listed in the Arduino Library Manager as "PID"
- **Version compared:** 1.2.1, commit `524a426` (31 May 2024), files
  `PID_v1.h` and `PID_v1.cpp`
- **Design notes:** Brett Beauregard's blog series
  [Improving the Beginner's PID](http://brettbeauregard.com/blog/2011/04/improving-the-beginners-pid-introduction/)

This is the most widely used PID library for Arduino, and the design that
the popular Python package [simple-pid](https://github.com/m-lundberg/simple-pid)
is based on. It is written in C++ for Arduino boards.

### Summary

The core algorithm is the same as the reference. Without filtering and
saturation, the two give the same outputs to within rounding error. There
are three main differences:

1. **Measurement filter:** the reference filters the measurement; the
   Arduino library doesn't.
2. **Derivative term:** the reference uses the derivative of the filtered
   measurement; the Arduino library uses the difference of the raw
   measurement.
3. **Behaviour after the control signal saturates:** the two leave the
   limit at different times.

### Similarities

- **The same core PI algorithm.** The reference uses the incremental
  (velocity) form, which adds an increment to the previous control signal.
  The Arduino library uses the position form, with an explicit sum for the
  integral term. These are algebraically equivalent: with no filtering or
  saturation, the outputs are identical to within rounding error (see the
  [numerical comparison](#numerical-comparison)). This is also an
  independent check of this repository's implementation in that case.
- **Derivative on the measurement, not the error,** so a setpoint change
  doesn't cause a derivative kick.
- **Protection against integrator windup,** and output limits.
- **Bumpless switching** from manual to automatic mode.

### Main differences

**1. Measurement filter.** The reference passes the measurement through a
second-order low-pass filter before it is used by all three terms. The
Arduino library uses the raw measurement. With the reference's default
filter (`TfTs = 10`), the outputs differ by up to 1.5 for P control and
3.2 for PI control on the test inputs. With a negligible filter
(`TfTs = 0.01`), they are identical.

**2. Derivative term.** The reference takes the derivative from the
filter's state `dyf`, the derivative of the filtered measurement. The
Arduino library uses the difference between consecutive raw measurements,
which amplifies measurement noise. On the PID test inputs, the outputs
differ by up to 0.18 even with a negligible filter.

**3. Behaviour after the control signal saturates.** Both hold the output
at the limit, but they come off it differently when the error reverses.
In the reference's incremental form, the stored control signal is the
saturated value, so the next increment moves the output off the limit
immediately. The Arduino library clamps its integral sum to the output
limits, but the sum can stay near the limit, so the output stays high for
longer. In the saturation test (PI control, limits ±3), the outputs are
identical until the limit is reached. At the step where the error reverses
(step 7), the reference gives -1.21 and the Arduino library 0.20.

### Other differences

- **Timing:** the reference compensates for variable execution periods
  (`Tx`); the Arduino library assumes a fixed sample time and skips calls
  that come too early.
- **Modes and inputs:** the Arduino library has no tracking mode or
  feedforward input.
- **Setpoint weighting:** the reference has a weight `b` on the
  proportional term; the Arduino library offers proportional on error or
  on measurement.
- **Gains:** the Arduino library's integral and derivative gains are per
  second; the reference's are per sample.

### Numerical comparison

The library was compiled on a desktop computer with a minimal stub for the
Arduino clock function `millis()`, and run on the inputs of the
conformance test cases in automatic mode, with a sample time of 1 second
(so its gains are per sample, as in the reference), zero initial states,
and the same output limits. To separate the effect of the measurement
filter, the reference was also run with a negligible filter time constant
(`TfTs = 0.01`, which makes the filtered measurement equal to the
measurement).

| Test inputs | Reference filter | Maximum difference in `u` | Cause |
| --- | --- | --- | --- |
| P_step | `TfTs = 10` | 1.51 | Measurement filter |
| P_step | `TfTs = 0.01` | 0 | (identical) |
| PI_step | `TfTs = 10` | 3.23 | Measurement filter |
| PI_step | `TfTs = 0.01` | 4.4e-16 | (identical to rounding) |
| PID_step | `TfTs = 0.01` | 0.18 | Derivative term |
| PID_antiwindup_step (PI, limits ±3) | `TfTs = 0.01` | 1.57 | Behaviour after saturation |

The comparison was made with 64-bit `double` arithmetic. On 8-bit AVR
Arduino boards, where `double` is 32 bits, results would differ slightly.
Manual mode, mode switching and variable sample times were not compared,
because the two libraries handle them differently by design.

## Reference

[1] E. Sundström, T. Hägglund, M. Bauer, J. Eker, K. Soltesz,
"Reference Implementation of the PID Controller,"
*IFAC-PapersOnLine*, Volume 58, Issue 7, 2024, Pages 370-375,
<https://doi.org/10.1016/j.ifacol.2024.08.090>
