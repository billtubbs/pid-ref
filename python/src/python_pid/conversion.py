"""Conversion of continuous-time PID parameters to controller gains.

The controller works in time scaled so that the nominal sample period
is Ts = 1 (Sundström et al., 2024, section 3.5). Its gains ki and kd,
and the filter time constant TfTs, are therefore expressed per sample
period, not per unit of time. See the Control Law section of the main
README.
"""


def discrete_gains(kp, ki, kd, Ts, Tf):
    """Convert continuous-time PID gains to the controller's parameters.

    The continuous-time controller is the linear form (Eq. 3 of the
    reference)

        u(t) = kp e(t) + ki ∫ e(τ) dτ + kd de(t)/dt

    with the measurement filter Yf(s) = Y(s) / (Tf s + 1)^2. For the
    parallel form with gain K, integral time Ti and derivative time Td
    (Eq. 1), use kp = K, ki = K / Ti and kd = K Td (Eq. 4).

    Args:
        kp: Proportional gain.
        ki: Integral gain, in 1/time units (0 for P or PD control).
        kd: Derivative gain, in time units.
        Ts: Nominal sample period, in the same time units as ki and kd.
        Tf: Measurement filter time constant, in the same time units.
            Must be positive.

    Returns:
        dict: Keyword arguments kp, ki, kd and TfTs for PIDController.

    Note:
        The controller treats ki == 0 as P or PD control: the integral
        state is replaced by the bias u0 (see PIDController).

    Example:
        PI controller with K = 0.5 and Ti = 20 s, sampled every 0.1 s:

        >>> params = discrete_gains(0.5, 0.5 / 20, 0.0, Ts=0.1, Tf=0.2)
        >>> {k: round(v, 6) for k, v in params.items()}
        {'kp': 0.5, 'ki': 0.0025, 'kd': 0.0, 'TfTs': 2.0}
    """
    if not Ts > 0:
        raise ValueError(f"Ts must be positive, got {Ts}")
    if not Tf > 0:
        raise ValueError(
            f"Tf must be positive, got {Tf}: the controller always has a "
            "measurement filter"
        )
    return {
        "kp": kp,
        "ki": ki * Ts,
        "kd": kd / Ts,
        "TfTs": Tf / Ts,
    }
