# Runtime execution loop for the PID controller.
#
# Julia has no class inheritance, so instead of subclassing a runtime
# and overriding its get_* and set_u methods (as in the Python version),
# the signal I/O functions are passed in as fields.

"""
    PIDRuntime(controller; Ts=1.0, get_r, get_y, get_uff, get_utrack,
               get_uman, set_u, auto=true, track=false, windup=:none)

Runtime environment for executing a PID controller in real time.

The `get_*` functions take no arguments and return the current signal
value (default: `0.0`). `set_u(u)` sends the control signal to the
actuator (default: does nothing). Set `stop = true` (for example, from
`set_u` or from another task) to end [`run!`](@ref).
"""
Base.@kwdef mutable struct PIDRuntime
    controller::PIDController
    Ts::Float64 = 1.0

    # Signal I/O
    get_r::Function = () -> 0.0
    get_y::Function = () -> 0.0
    get_uff::Function = () -> 0.0
    get_utrack::Function = () -> 0.0
    get_uman::Function = () -> 0.0
    set_u::Function = u -> nothing

    # Runtime state
    stop::Bool = false
    auto::Bool = true
    track::Bool = false
    windup::Symbol = :none
    t_old::Float64 = NaN
end

PIDRuntime(controller::PIDController; kwargs...) =
    PIDRuntime(; controller, kwargs...)

"""
    run!(rt::PIDRuntime)

Run the control loop at sample time `rt.Ts` until `rt.stop` is set.

`sleep` only suspends the current task, so the loop can run in the
background with `task = @async run!(rt)` and be stopped later with
`rt.stop = true`.
"""
function run!(rt::PIDRuntime)
    rt.t_old = time()
    while !rt.stop
        # Time when loop starts
        t0 = time()

        # Read signals from runtime or hardware
        r = rt.get_r()
        y = rt.get_y()
        uff = rt.get_uff()
        utrack = rt.get_utrack()
        uman = rt.get_uman()

        # Compute time between two executions
        t = time()
        Tx = (t - rt.t_old) / rt.Ts

        # Invoke the PID update and send control signal
        u = rt.controller(r, y; uff, uman, utrack, Tx, track=rt.track,
                          auto=rt.auto, windup=rt.windup)
        rt.set_u(u)

        # State update
        rt.t_old = t

        # Sleep for remaining time (non-blocking)
        sleep_time = rt.Ts - (time() - t0)
        if sleep_time > 0
            sleep(sleep_time)
        end
    end
    return rt
end
