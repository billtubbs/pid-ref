# Second-order measurement filter for the PID controller.
#
# Filters the process measurement and computes its filtered derivative
# for use in the D-term of the PID controller.

"""
    filter_update(y, yf, dyf, a11, a12, a21, a22, b1, b2, TfTs, Tx=1.0,
                  Tx_old=NaN)

Pure function for the measurement filter update: a critically damped
second-order filter, re-discretized whenever `Tx` changes.

# Arguments
- `y`: process measurement
- `yf`, `dyf`: previous filtered output and filtered derivative
- `a11`, `a12`, `a21`, `a22`, `b1`, `b2`: filter coefficients
- `TfTs`: filter time constant as a multiple of the nominal sample time
- `Tx`: execution period, normalized by the nominal sample time
- `Tx_old`: previous execution period (`NaN` on the first call)

# Returns
`(yf, dyf, a11, a12, a21, a22, b1, b2, Tx_old)`: filtered output and
derivative, the coefficients and `Tx_old` for the next call.
"""
function filter_update(y, yf, dyf, a11, a12, a21, a22, b1, b2, TfTs,
                       Tx=1.0, Tx_old=NaN)
    # Rediscretize to match execution period
    # (Tx_old = NaN on the first call, and NaN != Tx is always true)
    if Tx != Tx_old
        a11, a12, a21, a22, b1, b2 = zoh_Fy(TfTs, Tx)
    end

    # State update
    yf1 = yf
    Tx_old = Tx
    yf = a11 * yf1 + a12 * dyf + b1 * y
    dyf = a21 * yf1 + a22 * dyf + b2 * y

    return yf, dyf, a11, a12, a21, a22, b1, b2, Tx_old
end

"""
    MeasurementFilter(TfTs=10.0)

Second-order measurement filter with automatic re-discretization when
the execution period changes. Call it as `yf, dyf = filter(y, Tx)`.

The number type `T` of the parameters and states is taken from `TfTs`
(`Float64` unless given another floating-point type).
"""
mutable struct MeasurementFilter{T<:Real}
    # Filter time constant parameter
    TfTs::T

    # Filter parameters (computed on first call)
    a11::T
    a12::T
    a21::T
    a22::T
    b1::T
    b2::T

    # Filter state
    yf::T
    dyf::T
    Tx_old::T
end

function MeasurementFilter{T}(TfTs=10.0) where {T<:Real}
    nan = T(NaN)
    return MeasurementFilter{T}(TfTs, nan, nan, nan, nan, nan, nan,
                                zero(T), zero(T), nan)
end

MeasurementFilter(TfTs=10.0) = MeasurementFilter{float(typeof(TfTs))}(TfTs)

"""
    (filter::MeasurementFilter)(y, Tx=1.0)

Apply the filter to measurement `y` and return `(yf, dyf)`, the
filtered output and filtered derivative.
"""
function (f::MeasurementFilter)(y, Tx=1.0)
    (f.yf, f.dyf, f.a11, f.a12, f.a21, f.a22, f.b1, f.b2, f.Tx_old) =
        filter_update(y, f.yf, f.dyf, f.a11, f.a12, f.a21, f.a22, f.b1,
                      f.b2, f.TfTs, Tx, f.Tx_old)
    return f.yf, f.dyf
end

"""
    reset!(filter::MeasurementFilter)

Reset the filter state to zero.
"""
function reset!(f::MeasurementFilter{T}) where {T}
    f.yf = zero(T)
    f.dyf = zero(T)
    f.Tx_old = T(NaN)
    return f
end
