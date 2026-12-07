"""
    PIDRef

Julia implementation of the reference PID controller by Sundström et al.
(2024), using the incremental (velocity) form for intrinsic integrator
anti-windup and bumpless transfer.

Reference:
    E. Sundström, T. Hägglund, M. Bauer, J. Eker, K. Soltesz,
    Reference Implementation of the PID Controller,
    IFAC-PapersOnLine, Volume 58, Issue 7, 2024, Pages 370-375,
    https://doi.org/10.1016/j.ifacol.2024.08.090
"""
module PIDRef

include("zoh_pid.jl")
include("anti_windup.jl")
include("measurement_filter.jl")
include("pid.jl")
include("run.jl")

export zoh_Fy
export anti_windup
export MeasurementFilter, filter_update
export PIDController, pid_update
export PIDRuntime, run!
export reset!

end # module
