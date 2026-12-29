# Comparison with Other Python PID Implementations

This note compares the Python implementation in this repository, which
follows the reference algorithm of Sundström et al. (2024) [[1]](#reference),
with other publicly available Python PID implementations. For C++ (Arduino)
implementations, see [cpp/COMPARISON.md](../cpp/COMPARISON.md).

These comparisons were made by Claude Opus 5.5 (an AI model by Anthropic),
working with the repository owner, on 7 December 2026, by reviewing each
implementation's source code and running it on inputs from this
repository's conformance tests. They describe the versions stated in each
section.

## copybit/PID.code

- **Repository:** <https://github.com/copybit/PID.code> (MIT licence)
- **Version compared:** commit `b2b58fa` (18 April 2026), file `python/PID.py`

This repository is in the same GitHub account (copybit) as the reference
pseudo-code that this repository implements
([copybit/pid](https://github.com/copybit/pid)), and its README describes it
as a "teaching, experimentation, and reference codebase for practical PID
implementation". However, it is **not an implementation of the Sundström
et al. algorithm**. It implements a different PID design, so it can't be
checked against the conformance tests in [tests](../tests).

### Differences in the algorithm

| | Sundström et al. reference (this repository) | copybit/PID.code |
| --- | --- | --- |
| Measurement filter | Built in, always applied. Second-order, critically damped, exact zero-order-hold discretization; also provides the filtered derivative `dyf` | Separate `filter()` method, called by the user. Two first-order stages in series, with a different discretization (`a = Dt/(Tf + Dt/2)`) |
| Derivative term | Uses the filter's derivative state `dyf` | Finite difference of the measurement, with setpoint weight `c` |
| Anti-windup | External `windup` flag that stops integration in the direction of saturation | Back-calculation with tracking time constant `Tt` |
| Timing | Variable execution period `Tx` (normalized by the nominal sample time) | Fixed sample time `Dt` |
| Integral gain | Discrete: `Dui = ki*(r - yf)*Tx` | Continuous: `du_i = ki*Dt*(r - y)` |
| Modes | `auto` and `track` flags | `mode` string: `"AUTO"`, `"MAN"` or `"TRACK"` |
| Rate limits | None | `dumin`, `dumax` on the control signal increment |
| Initial state | All states zero | Initialized from the first `r` and `y` (bumpless start) |

Both use the incremental (velocity) form, setpoint weighting `b` on the
proportional term, a bias `u0` for P and PD control, output limits and a
feedforward input.

### Numerical comparison

To see how close the outputs are, the copybit controller was run on the
inputs of two of the conformance test cases, with settings chosen to match
the reference as closely as its design allows: the same gains, `Dt = 1`,
`Tf = 10` (so `Tf/Dt` equals the reference's `TfTs = 10`), zero initial
states, back-calculation turned off (`Tt = inf`), and the measurement
passed through its `filter()` before `control()`.

| Step | P_step: reference `u` | P_step: copybit `u` | PI_step: reference `u` | PI_step: copybit `u` |
| --- | --- | --- | --- | --- |
| 1 | -0.002324 | -0.004505 | -0.003486 | -0.006758 |
| 2 | -0.005733 | -0.006898 | -0.009762 | -0.012600 |
| 3 | +0.989103 | +0.985330 | +1.479625 | +1.472294 |
| 4 | +0.975012 | +0.965288 | +1.953041 | +1.934895 |
| 5 | +0.958131 | +0.951320 | +2.415226 | +2.396587 |
| 6 | +0.946810 | +0.942451 | +2.877309 | +2.858943 |

The outputs are similar but differ by roughly 0.1–2%, even for P-only
control, mainly because of the different measurement filters. The
conformance tests require agreement within a relative tolerance of 1e-10.
The other test cases (irregular `Tx`, the `windup` flag) have no equivalent
in the copybit interface.

The comparison was made with this script, run from the repository root
with `PID.py` from copybit/PID.code on the Python path:

```python
import csv, math
from PID import PID  # copybit/PID.code/python/PID.py

for name, kp, ki in [("P_step", 1.0, 0.0), ("PI_step", 1.0, 0.5)]:
    with open(f"tests/data/{name}.csv") as f:
        rows = list(csv.DictReader(f))
    pid = PID(
        kp=kp,
        ki=ki,
        kd=0.0,
        Dt=1.0,
        Tf=10.0,
        Tt=math.inf,
        minlim=-10.0,
        maxlim=10.0,
    )
    pid.init(0.0, 0.0, 0.0, 0.0)  # zero initial states, like the reference
    for row in rows[:6]:
        yf = pid.filter(float(row["y"]))
        u = pid.control(float(row["r"]), yf)
        print(name, float(row["u"]), u)
```

### Conclusion

The two are different designs of a practical PID controller, not two
implementations of the same algorithm. A meaningful comparison between them
would be a closed-loop one: run both on the same simulated plant and
compare their responses (for example settling time, overshoot and control
effort), rather than test for identical outputs.

## Reference

[1] E. Sundström, T. Hägglund, M. Bauer, J. Eker, K. Soltesz,
"Reference Implementation of the PID Controller,"
*IFAC-PapersOnLine*, Volume 58, Issue 7, 2024, Pages 370-375,
<https://doi.org/10.1016/j.ifacol.2024.08.090>
