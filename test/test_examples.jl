module ExampleTests

# Every script in examples/features runs, gives the right answer, and can show its plot.
using SimulationLink, Test

const FOLDER = joinpath(pkgdir(SimulationLink), "examples", "features")
const SCRIPTS = filter(endswith(".jl"), readdir(FOLDER))

const CHECKS = Dict(
    "01_first_model.jl" =>
        e -> isapprox(e.out["speed"][end], 24; rtol = 0.001) &&
             e.again["speed"] == e.out["speed"],
    "02_plot_and_measure.jl" =>
        e -> isapprox(e.strongest, 1 / pi; rtol = 0.1) &&
             isapprox(e.info.overshoot, 100exp(-pi * 0.1 / sqrt(0.99)); rtol = 0.1),
    "03_solvers.jl" =>
        e -> length(e.stiff.time) < 500 &&
             all(r -> isapprox(r["y"][end], e.exact; atol = 1e-4), (
            e.usual, e.stiff, e.fixed)),
    "04_trim.jl" =>
        e -> isapprox(e.op["thrust"], e.by_hand; rtol = 1e-6) &&
             isapprox(e.out["speed"][end], 60; atol = 1e-4),
    "05_linearise.jl" =>
        e -> isapprox(prod(e.down.poles), 9.81; rtol = 1e-4) &&
             isapprox(prod(e.up.poles), -9.81; rtol = 1e-4) &&
             isapprox(e.to_rate.C, [1 0]; atol = 1e-6),
    "06_bode.jl" =>
        e -> isapprox(e.phase_margin, margin_by_hand(); atol = 0.1) && isnan(e.gain_margin),
    "07_step_response.jl" =>
        e -> isapprox(maximum(e.s.response), 1 + exp(-pi * 1 / sqrt(1.5)); atol = 1e-3),
    "08_pid_control.jl" =>
        e -> maximum(e.good["temperature"]) < 66 < 80 < maximum(e.bad["temperature"]) &&
             isapprox(e.good["temperature"][end], 60; atol = 0.1),
    "09_sampled_control.jl" =>
        e -> isapprox(e.out["speed"][end], 100; atol = 0.1) &&
             e.changes("smooth.out") <= 40 < 100 < e.changes("pid.out"),
    "10_own_calculations.jl" =>
        e -> isapprox(e.out.time[e.k], 15; atol = 0.1) &&
             isapprox(maximum(e.out["L"]), 0.5 * e.air_density(2000) * 60^2 * 16 * 1.5; rtol = 0.01),
    "11_subsystems_and_tags.jl" => e -> isapprox(e.out["y"][end], 1; atol = 0.02),
    "12_enabled_and_triggered.jl" =>
        e -> isapprox(e.out["total"][end], 2; atol = 1e-5) &&
             isapprox(e.out["last_start"][end], 2.5; atol = 1e-5),
    "13_reusable_model.jl" =>
        e -> isapprox(e.out["a"][end], 1 - exp(-4); atol = 1e-5) &&
             isapprox(e.out["b"][end], 1 - exp(-1); atol = 1e-5),
    "14_input_data.jl" =>
        e -> isapprox(e.calm["pitch_rate"][findlast(<=(4), e.calm.time)], 0.02 * 10 / 9; atol = 3e-3) &&
             e.out["pitch_rate"] != e.calm["pitch_rate"],
    "15_new_block.jl" => e -> isapprox(e.period, 2pi * sqrt(1 / 9.81); rtol = 0.002),
    "16_parameter_study.jl" =>
        e -> length(e.study) == 4 &&
             all(((_, r),) -> isapprox(r["motor.out"][end], 10; rtol = 0.02), e.study),
    "17_generate_c.jl" =>
        e -> occursin("#include <math.h>", e.source) &&
             occursin("use a DiscreteIntegrator", e.reason),
    "18_sil_test.jl" => e -> e.r.passed,
    "19_stop_and_continue.jl" =>
        e -> isapprox(e.joined["level"][end], e.at_once["level"][end]; atol = 1e-6),
    "20_expressions_and_air.jl" =>
        e -> isapprox(e.out["speed"][end], fall_by_hand(e.out["altitude"][end]); rtol = 0.03) &&
             e.fastest > 1.4 * e.out["speed"][end],
    "21_real_time.jl" => e -> isapprox(e.out["level"][end], 1; atol = 0.1))

# The speed at which the drag equals the weight.
fall_by_hand(altitude) = sqrt(2 * 80 * 9.80 / (1.225 * exp(-altitude / 9500) * 0.7))

# The loop is (1.2 s + 3) / s * 20 / (s + 20) * (4 s + 6) / (s^2 + 3 s + 9).
function margin_by_hand()
    loop(w) = (
        s = complex(0, w); (1.2s + 3) / s * 20 / (s + 20) * (4s + 6) / (s^2 + 3s + 9))
    low, high = 1.0, 100.0
    for _ in 1:60
        middle = (low + high) / 2
        abs(loop(middle)) > 1 ? (low = middle) : (high = middle)
    end
    return 180 + rad2deg(angle(loop(low)))
end

has_compiler() =
    try
        SimulationLink.find_c_compiler()
        true
    catch e
        e isa ArgumentError || rethrow()
        false
    end

@test Set(SCRIPTS) == Set(keys(CHECKS))
list = read(joinpath(FOLDER, "README.md"), String)
@test all(name -> occursin("]($name)", list), SCRIPTS)

@testset "$name" for name in SCRIPTS
    if name == "18_sil_test.jl" && !has_compiler()
        @test_skip false
        continue
    end
    path, example = joinpath(FOLDER, name), Module(:Example)
    output = mktemp() do _, io
        redirect_stdout(() -> Base.include(example, path), io)
        flush(io)
        seekstart(io)
        read(io, String)
    end
    @test !isempty(output)
    @test Base.invokelatest(CHECKS[name], example)
    # The plot that it opens at the Julia prompt, but without a window.
    code = Meta.parseall(read(path, String)).args
    for command in filter(e -> Meta.isexpr(e, :&&) && e.args[1] == :(isinteractive()), code)
        call = command.args[2]
        push!(call.args, Expr(:kw, :window, false))
        session = Core.eval(example, call)
        @test !isempty(session.plots.signals)
        close(session)
    end
end

end
