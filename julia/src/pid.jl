# PID controller using the incremental (velocity) form, which provides
# intrinsic integrator anti-windup and bumpless transfer.

"""
    pid_update(r, yf, dyf, kp, ki, kd, umin, umax, u0, b,
               u_old, up_old, ud_old, uff_old;
               uff=0.0, uman=0.0, utrack=0.0, Tx=1.0,
               track=false, auto=true, windup=:none)

Pure function implementing the incremental PID algorithm.

# Arguments
- `r`: reference (setpoint) signal
- `yf`, `dyf`: filtered measurement and its filtered derivative
- `kp`, `ki`, `kd`: proportional, integral and derivative gains
- `umin`, `umax`: control signal limits
- `u0`: bias term for P or PD control
- `b`: setpoint weight for the proportional term
- `u_old`, `up_old`, `ud_old`, `uff_old`: previous control signal,
  P-term, D-term and feedforward signal
- `uff`: feedforward control signal
- `uman`: manual mode control signal
- `utrack`: tracking signal for bumpless transfer
- `Tx`: execution period, normalized by the nominal sample time
- `track`: tracking mode flag
- `auto`: automatic mode flag
- `windup`: active limit(s): `:none`, `:upper`, `:lower` or `:both`

# Returns
`(u, u_old, up_old, ud_old, uff_old, b)`: the control signal and the
updated states.
"""
function pid_update(r, yf, dyf, kp, ki, kd, umin, umax, u0, b,
                    u_old, up_old, ud_old, uff_old;
                    uff=0.0, uman=0.0, utrack=0.0, Tx=1.0,
                    track=false, auto=true, windup=:none)
    if auto
        if ki == 0
            u_old = u0  # Bias term if P or PD control
            up_old = 0
            ud_old = 0
            uff_old = 0
            b = 1
        end

        if track  # Tracking mode
            u_old = utrack
            up_old = 0
            ud_old = 0
            uff_old = 0
        end

        # Control signal increments
        Dup = kp * (b * r - yf) - up_old
        Dui = ki * (r - yf) * Tx
        Dui = anti_windup(Dui, windup)
        Dud = (-kd * dyf - ud_old) / Tx
        Duff = uff - uff_old

        # Add control signal increment
        Du = Dup + Dui + Dud + Duff
        u = u_old + Du
    else
        u = uman  # Manual control signal
    end

    # Saturate control signal
    u = max(min(u, umax), umin)

    # Update old signal states
    u_old = u
    up_old = kp * (b * r - yf)
    ud_old = -kd * dyf
    uff_old = uff

    return u, u_old, up_old, ud_old, uff_old, b
end

"""
    PIDController(kp, ki, kd; TfTs=10.0, umin=-Inf, umax=Inf, u0=0.0,
                  b=1.0)

PID controller using the incremental (velocity) form, with a
second-order measurement filter. Call it as `u = pid(r, y; ...)`.

# Arguments
- `kp`, `ki`, `kd`: proportional, integral and derivative gains
- `TfTs`: filter time constant as a multiple of the nominal sample time
- `umin`, `umax`: control signal limits
- `u0`: bias term for P or PD control
- `b`: setpoint weight for the proportional term

The number type `T` of the parameters and states is the promoted type
of the arguments (`Float64` for ordinary numbers).
"""
mutable struct PIDController{T<:Real}
    # Controller parameters
    kp::T
    ki::T
    kd::T
    umin::T
    umax::T
    u0::T
    b::T

    # Signal states
    u_old::T
    up_old::T
    ud_old::T
    uff_old::T

    # Measurement filter
    filter::MeasurementFilter{T}
end

function PIDController(kp, ki, kd; TfTs=10.0, umin=-Inf, umax=Inf,
                       u0=0.0, b=1.0)
    T = float(promote_type(typeof.((kp, ki, kd, TfTs, umin, umax, u0,
                                    b))...))
    return PIDController{T}(kp, ki, kd, umin, umax, u0, b,
                            zero(T), zero(T), zero(T), zero(T),
                            MeasurementFilter{T}(TfTs))
end

"""
    (pid::PIDController)(r, y; uff=0.0, uman=0.0, utrack=0.0, Tx=1.0,
                         track=false, auto=true, windup=:none)

Compute the control signal `u` from the reference `r` and measurement
`y`, and update the controller state. See [`pid_update`](@ref) for the
keyword arguments.

NaN inputs are not handled: if an input that the output depends on is
`NaN`, the output is `NaN`, and the internal state may be corrupted. Call
[`reset!`](@ref) before using the controller again. See the NaN Inputs
section of the README.
"""
function (pid::PIDController{T})(r, y; uff=zero(T), uman=zero(T),
                                 utrack=zero(T), Tx=one(T), track=false,
                                 auto=true, windup=:none) where {T}
    # Filter updates
    yf, dyf = pid.filter(y, Tx)

    # PID update
    u, pid.u_old, pid.up_old, pid.ud_old, pid.uff_old, pid.b =
        pid_update(r, yf, dyf, pid.kp, pid.ki, pid.kd, pid.umin,
                   pid.umax, pid.u0, pid.b, pid.u_old, pid.up_old,
                   pid.ud_old, pid.uff_old;
                   uff, uman, utrack, Tx, track, auto, windup)

    return u
end

"""
    reset!(pid::PIDController)

Reset the controller and filter states to zero.
"""
function reset!(pid::PIDController{T}) where {T}
    pid.u_old = zero(T)
    pid.up_old = zero(T)
    pid.ud_old = zero(T)
    pid.uff_old = zero(T)
    reset!(pid.filter)
    return pid
end

function Base.show(io::IO, pid::PIDController)
    print(io, "PIDController(kp=$(pid.kp), ki=$(pid.ki), kd=$(pid.kd), ",
          "TfTs=$(pid.filter.TfTs), umin=$(pid.umin), umax=$(pid.umax), ",
          "u0=$(pid.u0), b=$(pid.b))")
end
