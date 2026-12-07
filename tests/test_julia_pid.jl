# Unit tests for the Julia PID controller (PIDRef).
#
# Tests the controller against the same I/O data CSV files as the Python
# and C++ tests, with test cases loaded from test_cases.yaml.
#
# Run from the repository root with:
#     julia --project=julia -e 'using Pkg; Pkg.test()'

using Test
using YAML
using PIDRef

const TESTS_DIR = @__DIR__
const DATA_DIR = joinpath(TESTS_DIR, "data")

"""
    load_io_data(csv_file)

Load complete input-output data from a CSV file with columns
r, y, uff, uman, utrack, Tx, auto, track, u. Returns a `Dict` of
column vectors.
"""
function load_io_data(csv_file)
    lines = filter(!isempty, readlines(csv_file))
    header = split(lines[1], ',')
    rows = [split(line, ',') for line in lines[2:end]]
    col(name) = [row[findfirst(==(name), header)] for row in rows]
    data = Dict{String,Vector}()
    for name in ("r", "y", "uff", "uman", "utrack", "Tx", "u")
        data[name] = parse.(Float64, col(name))
    end
    for name in ("auto", "track")
        data[name] = lowercase.(col(name)) .== "true"
    end
    return data
end

const CONFIG = YAML.load_file(joinpath(TESTS_DIR, "test_cases.yaml"))

@testset "PIDRef" begin

    @testset "I/O data: $name" for name in sort(collect(keys(CONFIG["test_cases"])))
        spec = CONFIG["test_cases"][name]
        ctrl = CONFIG["controllers"][spec["controller"]]
        data = load_io_data(joinpath(DATA_DIR, spec["io_data"]))

        controller = PIDController(ctrl["kp"], ctrl["ki"], ctrl["kd"];
                                   umin=ctrl["umin"], umax=ctrl["umax"])

        outputs = [
            controller(data["r"][i], data["y"][i];
                       uff=data["uff"][i], uman=data["uman"][i],
                       utrack=data["utrack"][i], Tx=data["Tx"][i],
                       track=data["track"][i], auto=data["auto"][i])
            for i in eachindex(data["r"])
        ]

        # Elementwise comparison, same tolerances as the Python tests
        @test all(isapprox.(outputs, data["u"]; rtol=1e-10, atol=1e-12))
    end

    @testset "zoh_Fy" begin
        a11, a12, a21, a22, b1, b2 = zoh_Fy(10.0, 1.0)
        # Unit steady-state gain: yf = y and dyf = 0 is an equilibrium
        @test a11 + b1 ≈ 1.0
        @test a21 + b2 ≈ 0.0
        h2 = exp(-0.1)
        @test a12 == h2
    end

    @testset "anti_windup" begin
        @test anti_windup(0.5) == 0.5
        @test anti_windup(0.5, :none) == 0.5
        @test anti_windup(0.5, nothing) == 0.5
        @test anti_windup(0.5, :upper) == 0.0
        @test anti_windup(-0.5, :upper) == -0.5
        @test anti_windup(0.5, :lower) == 0.5
        @test anti_windup(-0.5, :lower) == 0.0
        @test anti_windup(0.5, :both) == 0.0
        @test anti_windup(-0.5, :both) == 0.0
        @test_throws ArgumentError anti_windup(0.5, :up)
    end

    @testset "MeasurementFilter" begin
        f = MeasurementFilter()
        @test f.TfTs == 10.0
        # Converges to a constant input with zero derivative
        for _ in 1:500
            f(2.0)
        end
        yf, dyf = f(2.0)
        @test yf ≈ 2.0
        @test abs(dyf) < 1e-12
        # Pure function gives the same result as the object
        g = MeasurementFilter(5.0)
        state = (0.0, 0.0, NaN, NaN, NaN, NaN, NaN, NaN, NaN)
        for (y, Tx) in zip([1.0, 0.5, -0.2], [1.0, 1.3, 0.8])
            state = filter_update(y, state[1:8]..., 5.0, Tx, state[9])
            @test g(y, Tx) == state[1:2]
        end
        reset!(g)
        @test (g.yf, g.dyf) == (0.0, 0.0)
        @test isnan(g.Tx_old)
    end

    @testset "PIDController" begin
        pid = PIDController(1.0, 0.5, 0.1; umin=-10.0, umax=10.0)
        @test repr(pid) == "PIDController(kp=1.0, ki=0.5, kd=0.1, " *
                           "TfTs=10.0, umin=-10.0, umax=10.0, u0=0.0, b=1.0)"

        # Defaults: no saturation limits
        @test PIDController(1.0, 0.5, 0.0).umax == Inf

        # Integer arguments are accepted and converted
        pid_int = PIDController(1, 0, 0)
        @test pid_int isa PIDController{Float64}
        @test pid_int(1, 0) isa Float64

        # Float32 parameters give a Float32 controller
        pid32 = PIDController(1.0f0, 0.5f0, 0.0f0; TfTs=10.0f0,
                              umin=-Inf32, umax=Inf32, u0=0.0f0, b=1.0f0)
        @test pid32 isa PIDController{Float32}
        @test pid32(1.0f0, 0.0f0) isa Float32

        # Manual mode passes uman through, saturated
        @test pid(1.0, 0.0; auto=false, uman=3.0) == 3.0
        @test pid(1.0, 0.0; auto=false, uman=20.0) == 10.0

        # reset! returns the controller to its initial state
        u1 = PIDController(1.0, 0.5, 0.1)(1.0, 0.2)
        reset!(pid)
        @test pid(1.0, 0.2) == u1
    end

    @testset "PIDRuntime" begin
        n_calls = Ref(0)
        rt = PIDRuntime(PIDController(1.0, 0.5, 0.0); Ts=0.01,
                        get_r=() -> 1.0)
        rt.set_u = u -> (n_calls[] += 1; n_calls[] >= 5 && (rt.stop = true))
        run!(rt)
        @test n_calls[] == 5
        @test rt.controller.u_old > 0
    end

    # NaN inputs
    #
    # The reference implementation does not specify how NaN inputs are
    # handled. This repository follows the pseudo-code as written: a NaN
    # in any input that the output depends on gives a NaN output in that
    # step, the internal state may be corrupted afterwards, and reset!
    # must be called before the controller is used again.
    @testset "NaN inputs" begin
        controllers = Dict(
            "PID" => () -> PIDController(1.0, 0.5, 0.1; umin=-10.0, umax=10.0),
            "P" => () -> PIDController(1.0, 0.0, 0.0; umin=-10.0, umax=10.0),
        )
        # Inputs the output depends on, with the mode in which each is used
        nan_inputs = Dict(
            :r => (;), :y => (;), :uff => (;), :Tx => (;),
            :utrack => (track=true,), :uman => (auto=false,),
        )
        normal_inputs = (r=1.0, y=0.5, uff=0.0, uman=0.0, utrack=0.0, Tx=1.0)
        run_normal_steps(pid, n=3) = [pid(1.0, 0.1 * k) for k in 0:n-1]
        call(pid, inputs) = pid(inputs.r, inputs.y;
                                Base.structdiff(inputs, NamedTuple{(:r, :y)})...)

        @testset "NaN $name gives NaN output ($ctrl)" for
                ctrl in sort(collect(keys(controllers))),
                name in sort(collect(keys(nan_inputs)))
            pid = controllers[ctrl]()
            run_normal_steps(pid)
            inputs = merge(normal_inputs, nan_inputs[name],
                           NamedTuple{(name,)}((NaN,)))
            @test isnan(call(pid, inputs))
        end

        @testset "NaN measurement in manual mode" begin
            # In manual mode the output is uman, so a NaN measurement
            # doesn't affect it (although it still enters the filter state)
            pid = controllers["PID"]()
            run_normal_steps(pid)
            @test pid(1.0, NaN; uman=2.0, auto=false) == 2.0
        end

        @testset "Unused NaN tracking signal" begin
            pid = controllers["PID"]()
            run_normal_steps(pid)
            @test !isnan(pid(1.0, 0.5; utrack=NaN, track=false))
        end

        @testset "NaN measurement persists" begin
            # Documents the current behaviour, which is not part of the
            # contract: later outputs are NaN even after valid
            # measurements return
            pid = controllers["PID"]()
            run_normal_steps(pid)
            pid(1.0, NaN)
            @test all(isnan, run_normal_steps(pid))
        end

        @testset "reset! after NaN ($ctrl)" for ctrl in sort(collect(keys(controllers)))
            pid = controllers[ctrl]()
            run_normal_steps(pid)
            pid(1.0, NaN)
            reset!(pid)
            @test run_normal_steps(pid) == run_normal_steps(controllers[ctrl]())
        end
    end

end
