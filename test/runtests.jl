using SimulationLink
using Test

# Runs every file, or only those named: Pkg.test(test_args = ["model", "order"])
const FILES = ["interface", "basic_blocks", "model", "order",
    "simulate", "signals", "postprocess", "display", "more_blocks",
    "linear", "sampled", "events", "functions", "subsystem", "tags", "conditional", "reference",
    "expressions", "nonlinear", "environment", "state", "live", "links",
    "pid", "motor_demo", "fixed_step", "stiff", "trim", "linearise", "responses",
    "tune", "harness", "six_dof", "modelfile", "ccode", "sil", "editor", "live_model", "examples", "parallel",
    "quality"]

@testset "SimulationLink" begin
    @testset "$name" for name in (isempty(ARGS) ? FILES : ARGS)
        include("test_$name.jl")
    end
end
