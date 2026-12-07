# python-pid

Python implementation of the reference PID controller defined by
Sundström, Hägglund, Bauer, Eker, and Soltesz (2024) [[1]](#reference).

Features: incremental (velocity) form with intrinsic anti-windup, a
second-order measurement filter, adaptive timing, auto/manual and
tracking modes with bumpless transfer.

For full documentation, the nomenclature and the C++ and Julia versions,
see the main repository: <https://github.com/billtubbs/pid-ref>

## Installation

```bash
pip install "git+https://github.com/billtubbs/pid-ref.git#subdirectory=python"
```

## Usage

```python
from python_pid import PIDController

controller = PIDController(kp=0.5, ki=0.1, kd=0.0, TfTs=10.0)

u = controller(r=1.0, y=0.5, Tx=1.0, auto=True)
```

## Comparison with Other Implementations

See [COMPARISON.md](COMPARISON.md) for how this implementation compares
with other Python PID implementations.

## Reference

[1] E. Sundström, T. Hägglund, M. Bauer, J. Eker, K. Soltesz,
"Reference Implementation of the PID Controller,"
*IFAC-PapersOnLine*, Volume 58, Issue 7, 2024, Pages 370-375,
<https://doi.org/10.1016/j.ifacol.2024.08.090>
