"""Tests of the conversion from continuous-time PID gains.

Checks discrete_gains and PIDController.from_continuous, and that the
converted controller in closed loop reproduces the continuous-time
closed loop described in the Control Law section of the README.
"""

import sys
from pathlib import Path

# Add parent directory to path for imports
sys.path.insert(0, str(Path(__file__).parent.parent))

import numpy as np
import pytest
from python_pid import PIDController, discrete_gains
from scipy import signal

# Plant G(s) = K / ((T1 s + 1)(T2 s + 1))
K, T1, T2 = 2.0, 2.0, 0.5


def test_discrete_gains_values():
    # PID in parallel form: K = 0.5, Ti = 20, Td = 2, Ts = 0.1, Tf = 0.2
    params = discrete_gains(0.5, 0.5 / 20, 0.5 * 2, Ts=0.1, Tf=0.2)
    assert params == pytest.approx(
        {"kp": 0.5, "ki": 0.0025, "kd": 10.0, "TfTs": 2.0}
    )


def test_discrete_gains_unit_sample_period():
    # With Ts = 1 the gains are unchanged
    params = discrete_gains(1.5, 0.3, 0.7, Ts=1.0, Tf=4.0)
    assert params == {"kp": 1.5, "ki": 0.3, "kd": 0.7, "TfTs": 4.0}


@pytest.mark.parametrize(
    "Ts, Tf", [(0.0, 1.0), (-0.1, 1.0), (0.1, 0.0), (0.1, -1.0)]
)
def test_discrete_gains_invalid(Ts, Tf):
    with pytest.raises(ValueError):
        discrete_gains(1.0, 0.1, 0.0, Ts=Ts, Tf=Tf)


def test_from_continuous():
    controller = PIDController.from_continuous(
        0.5, 0.025, 1.0, Ts=0.1, Tf=0.2, umin=-5.0, umax=5.0, b=0.5
    )
    assert controller.kp == 0.5
    assert controller.ki == pytest.approx(0.0025)
    assert controller.kd == pytest.approx(10.0)
    assert controller.filter.TfTs == pytest.approx(2.0)
    assert (controller.umin, controller.umax) == (-5.0, 5.0)
    assert controller.b == 0.5


def continuous_step_response(kp, ki, kd, Tf, b, t):
    """Setpoint step response of the continuous-time closed loop.

    The controller is u = kp (b r - yf) + ki ∫(r - yf) dt - kd dyf/dt
    with yf = y / (Tf s + 1)^2, and the plant is G(s) above, so

        Y/R = K (kp b s + ki) Df / (s Dg Df + K (kd s^2 + kp s + ki))

    where Dg and Df are the denominators of G and the filter.
    """
    Dg = np.polymul([T1, 1.0], [T2, 1.0])
    Df = np.polymul([Tf, 1.0], [Tf, 1.0])
    num = K * np.polymul([kp * b, ki], Df)
    den = np.polyadd(
        np.polymul([1.0, 0.0], np.polymul(Dg, Df)),
        K * np.array([kd, kp, ki]),
    )
    _, y = signal.step(signal.TransferFunction(num, den), T=t)
    return y


def discrete_step_response(kp, ki, kd, Tf, b, Ts, t_end):
    """Setpoint step response with the converted controller.

    The plant is discretized with zero-order hold.
    """
    num = [K]
    den = np.polymul([T1, 1.0], [T2, 1.0])
    A, B, C, _, _ = signal.cont2discrete(
        signal.tf2ss(num, den), Ts, method="zoh"
    )
    controller = PIDController.from_continuous(kp, ki, kd, Ts=Ts, Tf=Tf, b=b)

    n = round(t_end / Ts)
    t = np.arange(n + 1) * Ts
    y = np.zeros(n + 1)
    x = np.zeros(A.shape[0])
    for k in range(n):
        u = controller(1.0, y[k])
        x = A @ x + B[:, 0] * u
        y[k + 1] = (C @ x)[0]
    return t, y


@pytest.mark.parametrize(
    "kp, ki, kd, b",
    [
        (1.0, 0.5, 0.0, 1.0),  # PI: K = 1, Ti = 2
        (1.0, 0.5, 0.0, 0.0),  # PI with setpoint weight 0
        (2.0, 0.8, 1.0, 1.0),  # PID: K = 2, Ti = 2.5, Td = 0.5
        (0.0, 0.2, 0.0, 1.0),  # Pure I controller
    ],
)
@pytest.mark.parametrize("Ts", [0.01, 0.005])
def test_closed_loop_matches_continuous(kp, ki, kd, b, Ts):
    Tf = 0.1
    t, y = discrete_step_response(kp, ki, kd, Tf, b, Ts, t_end=20.0)
    y_ref = continuous_step_response(kp, ki, kd, Tf, b, t)

    # Sampling and the zero-order hold add an effective delay of about
    # Ts / 2, so the error is of order Ts (about 0.15 Ts here)
    assert np.max(np.abs(y - y_ref)) < 0.5 * Ts


def test_closed_loop_independent_of_sample_period():
    """The same continuous gains give the same response at any Ts."""
    kp, ki, kd, Tf, b = 2.0, 0.8, 1.0, 0.1, 1.0
    _, y1 = discrete_step_response(kp, ki, kd, Tf, b, Ts=0.01, t_end=20.0)
    _, y2 = discrete_step_response(kp, ki, kd, Tf, b, Ts=0.005, t_end=20.0)
    # Compare at the common sample times
    assert np.max(np.abs(y1 - y2[::2])) < 0.005
