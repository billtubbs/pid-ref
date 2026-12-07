# Zero-order hold (ZOH) discretization for the measurement filter.

"""
    zoh_Fy(TfTs, Tx=1.0)

Compute the measurement filter parameters using zero-order hold
discretization.

# Arguments
- `TfTs`: filter time constant as a multiple of the nominal sample time
- `Tx`: execution period, normalized by the nominal sample time

# Returns
The six state-space coefficients `(a11, a12, a21, a22, b1, b2)`.
"""
function zoh_Fy(TfTs, Tx=1.0)
    # Help variables
    h1 = Tx / TfTs
    h2 = exp(-h1)
    h3 = h1 * h2
    h4 = h3 / TfTs

    # Filter parameters
    a11 = h2 + h3
    a12 = h2
    a21 = -h4
    a22 = h2 - h3
    b1 = 1 - h2 - h3
    b2 = h4

    return a11, a12, a21, a22, b1, b2
end
