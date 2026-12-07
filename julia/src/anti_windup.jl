# Anti-windup logic for the PID controller integral term.

const WINDUP_MODES = (:none, :upper, :lower, :both)

"""
    anti_windup(Dui, windup=:none)

Apply anti-windup logic to the integral increment `Dui`.

Prevents the integrator from accumulating error when the control signal
is saturated by restricting integration in the direction of saturation.

# Arguments
- `Dui`: integral control signal increment
- `windup`: which limit(s) are active: `:none`, `:upper`, `:lower` or
  `:both`. `nothing` is the same as `:none`.

# Returns
The modified integral increment.
"""
function anti_windup(Dui, windup::Symbol=:none)
    windup in WINDUP_MODES || throw(ArgumentError(
        "windup must be one of $(WINDUP_MODES), got :$(windup)"))

    # Prevent increase, decrease, or both
    if windup === :both || windup === :lower
        Dui = max(Dui, zero(Dui))
    end
    if windup === :both || windup === :upper
        Dui = min(Dui, zero(Dui))
    end
    return Dui
end

anti_windup(Dui, ::Nothing) = Dui
