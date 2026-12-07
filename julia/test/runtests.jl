# Entry point for `Pkg.test()`. The tests live in the shared tests/
# directory alongside the Python and C++ tests.
include(joinpath(@__DIR__, "..", "..", "tests", "test_julia_pid.jl"))
