## Julia PID Controller Implementation

Julia implementation of the standard PID controller based on the reference by Sundström et al. (2024)[[1]](#reference). It mirrors the Python implementation in [python_pid](../python_pid) and is tested against the same I/O data.

### Files

- `src/PIDRef.jl` - Package module
- `src/pid.jl` - `PIDController` and the pure function `pid_update`
- `src/measurement_filter.jl` - `MeasurementFilter` and the pure function `filter_update`
- `src/anti_windup.jl` - Anti-windup logic
- `src/zoh_pid.jl` - Zero-order hold discretization (`zoh_Fy`)
- `src/run.jl` - Real-time execution loop (`PIDRuntime`, `run!`)
- `test/runtests.jl` - Runs the shared tests in [tests/test_julia_pid.jl](../tests/test_julia_pid.jl)

### Installation

From the repository root:

```julia
using Pkg
Pkg.develop(path="julia_pid")
```

### Usage Example

```julia
using PIDRef

# Create PI controller (no derivative)
controller = PIDController(0.5, 0.1, 0.0; TfTs=10.0, umin=-10.0, umax=10.0)

# In control loop
r = 1.0   # Setpoint
y = 0.5   # Measurement
Tx = 1.0  # Normalized execution period

u = controller(r, y; Tx, auto=true)

# With anti-windup when the actuator is at its upper limit
u = controller(r, y; Tx, windup=:upper)
```

`kp`, `ki` and `kd` are positional; the other parameters and all
signals except `r` and `y` are keyword arguments, as in the reference
pseudo-code `PID(r,y;uff,uman,utrack,Tx,track,auto,windup)`.

### Runtime Environment

Julia has no class inheritance, so instead of subclassing the runtime
you pass in the signal I/O functions:

```julia
rt = PIDRuntime(controller; Ts=0.1,
                get_r=() -> read_setpoint(),
                get_y=() -> read_sensor(),
                set_u=u -> write_actuator(u))

task = @async run!(rt)  # Runs in the background
# ...
rt.stop = true          # Stops the loop
```

### Running the Tests

From the repository root:

```bash
julia --project=julia_pid -e 'using Pkg; Pkg.test()'
```

### Reference

[1] E. Sundström, T. Hägglund, M. Bauer, J. Eker, K. Soltesz,
"Reference Implementation of the PID Controller,"
*IFAC-PapersOnLine*, Volume 58, Issue 7, 2024, Pages 370-375,
[https://doi.org/10.1016/j.ifacol.2024.08.090](https://doi.org/10.1016/j.ifacol.2024.08.090)
