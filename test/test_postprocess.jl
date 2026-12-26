module PostprocessTests

using SimulationLink, Test
import RecipesBase
using SimulationLink: inports

@testset "scopes with several inputs" begin
    @test [p.name for p in inports(Scope())] == [:in]
    @test [p.name for p in inports(Scope(2))] == [:in1, :in2]
    @test [p.size for p in inports(Scope((3,), ()))] == [(3,), ()]
    @test [p.size for p in inports(Scope(2; size = (3,)))] == [(3,), (3,)]
    for b in (Scope(2), Scope((3,), ()))
        @test check_block(b)
    end
    @test_throws "one label for each" Scope(2; labels = "a")
    @test_throws "must be one of" Scope(; layout = "stacked")
    @test_throws "at least one input" Scope(0)

    m = Model("m")
    add!(m, "a", Scope(3; size = (2,), layout = "separate", labels = "x, y, z"))
    add!(m, "b", Scope((3,), ()))
    add!(m, "c", Scope())
    path = joinpath(mktempdir(), "m.toml")
    save_model(path, m)
    again = load_model(path)
    @test [(b.sizes, b.layout, b.labels) for b in again.blocks] ==
          [(b.sizes, b.layout, b.labels) for b in m.blocks]
end

# A result with chosen points: `a` is a scalar and `v` a 2-vector.
function made(time, a, v = [a'; 2a'])
    SimulationResult(Float64.(time), Float64.([a'; v]),
        Dict("a.out" => SimulationLink.SignalSlot(1:1, ()), "v.out" =>
            SimulationLink.SignalSlot(2:3, (2,))))
end

@testset "values between points" begin
    r = made([0, 1, 1, 3], [0, 2, 5, 9])
    @test signal_at(r, "a", 0.5) == 1 && signal_at(r, "a", 1) == 5 &&
          signal_at(r, "a", 2) == 7 && signal_at(r, "a", 3) == 9
    @test signal_at(r, "v", 2) == [7, 14]
    @test signal_at(r, "a", [0, 2]) == [0, 7] && signal_at(r, "v", [0, 2]) == [0 0; 7 14]
    @test_throws "no value at 4" signal_at(r, "a", 4)
    @test_throws "no signal named `b`" signal_at(r, "b", 1)

    e = resample_signals(r, 0.5)
    @test e.time == 0:0.5:3 && e["a"] == [0, 1, 5, 6, 7, 8, 9]
    @test length(resample_signals(made([0, 0.3], [0, 1]), 0.1).time) == 4
    @test_throws "positive" resample_signals(r, 0)
    @test_throws "within the run" resample_signals(r, [2, 4])
end

@testset "statistics" begin
    # Uneven points: 0 for 9 s, a jump, and 10 for 1 s.
    r = made([0, 9, 9, 9.5, 9.9, 10], [0, 0, 10, 10, 10, 10])
    s = signal_statistics(r, "a")
    @test s.mean ≈ 1 && s.rms ≈ sqrt(10) && s.std ≈ 3
    @test (s.minimum, s.maximum, s.peak_to_peak) == (0, 10, 10)
    @test signal_statistics(r, "a"; from = 9).mean == 10
    @test signal_statistics(r, "a"; from = 9).minimum == 10       # not the value before the jump
    @test signal_statistics(r, "a"; to = 9).maximum == 0
    @test signal_statistics(r, "v").mean ≈ [1, 2]
    @test signal_statistics(r, "a"; from = 9.5, to = 9.5).mean == 10
    ramp = signal_statistics(made([0, 3], [0, 3]), "a")
    @test ramp.mean ≈ 1.5 && ramp.rms ≈ sqrt(3) && ramp.std ≈ sqrt(3 / 4)
    @test_throws "within the run" signal_statistics(r, "a"; to = 11)
    @test_throws "in order" signal_statistics(r, "a"; from = 5, to = 2)
end

@testset "step information" begin
    # A second-order system, with known answers for damping 0.5 and frequency 2.
    ζ, w = 0.5, 2.0
    m = Model("m")
    add!(m, "u", Step(time = 1, before = 1, after = 4))
    add!(m, "p", StateSpace([0 1; -w^2 -2ζ*w], [0, w^2], [1 0], 0; x0 = [1, 0]))
    connect!(m, "u.out" => "p.in")
    r = simulate(m; stop = 21, maxstep = 0.005)
    s = step_info(r, "p"; from = 1)
    @test s.overshoot ≈ 100exp(-π * ζ / sqrt(1 - ζ^2)) atol = 0.02
    @test s.peak_time ≈ π / (w * sqrt(1 - ζ^2)) atol = 0.01
    @test s.initial ≈ 1 atol = 1e-6
    @test s.final ≈ 4 atol = 1e-6
    @test s.undershoot < 0.01
    # Going down gives the same.
    down = step_info(r.time, -r["p"])
    @test down.overshoot ≈ s.overshoot atol = 1e-6

    lag = made(0:0.001:10, 1 .- exp.(-(0:0.001:10)))
    s = step_info(lag, "a"; final = 1)
    @test s.rise_time ≈ log(9) atol = 1e-5
    @test s.settling_time ≈ log(50) atol = 1e-5
    @test s.overshoot == 0
    @test step_info(lag, "a"; final = 1, settling = 0.05).settling_time ≈ log(20) atol = 1e-5
    @test isnan(step_info(lag, "a"; final = 2).settling_time)       # never gets there
    @test step_info(lag, "v"; final = 1).rise_time isa Vector
    @test all(isnan, step_info([0, 1], [3, 3])[(:rise_time, :settling_time, :overshoot)])
    @test_throws "between 0 and 1" step_info([0, 1], [0, 1]; settling = 2)
    @test_throws "as many values" step_info([0, 1], [0, 1, 2])

    # Of a linear model, with an exact final value.
    m = Model("l")
    add!(m, "u", Inport())
    add!(m, "p", TransferFunction([3], [1, 1]))
    add!(m, "i", Integrator())
    add!(m, "y", Outport())
    add!(m, "x", Outport())
    connect!(m, "u.out" => "p.in")
    connect!(m, "p.out" => "y.in")
    connect!(m, "u.out" => "i.in")
    connect!(m, "i.out" => "x.in")
    stable = step_info(linearise(m, "u", "p"))
    @test stable.final ≈ 3
    @test stable.rise_time ≈ log(9) atol = 0.01
    both = step_info(linearise(m))
    @test size(both) == (2, 1) && isnan(both[2, 1].rise_time)       # an integrator does not settle
end

@testset "spectrum" begin
    t = 0:0.001:4
    r = made(t, 0.5 .+ 2 .* sin.(2π * 5 .* t) .+ 0.1 .* sin.(2π * 40 .* t))
    for window in ("hann", "none")
        s = spectrum(r, "a"; window)
        at(f) = s.amplitude[argmin(abs.(s.frequency .- f))]
        @test at(5) ≈ 2 rtol = 1e-3
        @test at(40) ≈ 0.1 rtol = 0.01
        @test at(0) ≈ 0.5 atol = 1e-3
        @test at(20) < 1e-3
    end
    @test size(spectrum(r, "v"; from = 1, to = 3).amplitude, 2) == 2
    x = ComplexF64.(randn(8))
    @test SimulationLink.fourier(x) ≈
          [sum(x[n + 1] * cispi(-2k * n / 8) for n in 0:7) for k in 0:7]
    @test_throws "`window`" spectrum(r, "a"; window = "box")
    @test_throws "not before" spectrum(r, "a"; from = 1, to = 1)
end

@testset "signal names" begin
    inner = Model("inner")
    add!(inner, "u", Inport())
    add!(inner, "k", Gain(3))
    add!(inner, "y", Outport())
    connect!(inner, "u.out" => "k.in")
    connect!(inner, "k.out" => "y.in")
    name_signal!(inner, "k.out", "force")
    m = Model("m")
    add!(m, "c", Constant(2))
    add!(m, "s", inner)
    add!(m, "x", Integrator())
    add!(m, "view", Scope(2))
    add!(m, "o", Scope())
    connect!(m, "c.out" => "s.u")
    connect!(m, "s.y" => "x.in")
    connect!(m, "x.out" => "view.in1")
    connect!(m, "s.y" => "view.in2")
    connect!(m, "c.out" => "o.in")
    @test name_signal!(m, "x.out", " pitch rate ") === m
    name_signal!(m, "s.y", "o")                             # like a block, which is then not meant

    r = simulate(m; stop = 1)
    @test r["pitch rate"] == r["x.out"] && r["s/force"] == r["s/k.out"]
    @test all(==(6), r["o"]) && all(==(2), r["o.in"])
    @test signal_statistics(r, "pitch rate").maximum ≈ 6
    @test resample_signals(r, 0.1)["pitch rate"][end] ≈ 6
    @test_throws "`pitch rate`" r["none"]
    few = simulate(m; stop = 1, save = ["pitch rate", "c"])
    @test few["pitch rate"] == r["x.out"] && sort(collect(keys(few))) == ["c", "pitch rate"]
    path = joinpath(mktempdir(), "r.csv")
    save_csv(path, r, ["pitch rate"])
    @test readline(path) == "time,pitch rate"
    @test linearise(m, "o", "pitch rate").B ≈ linearise(m, "s.y", "x.out").B

    scopes = SimulationLink.describe_scopes(m)
    @test [s.label for s in scopes[1].signals] == ["pitch rate", "o"]

    # In a file, and copied with the model.
    path = joinpath(mktempdir(), "m.toml")
    save_model(path, m)
    again = load_model(path)
    @test SimulationLink.named_signals(again) == SimulationLink.named_signals(m) ==
          Dict("pitch rate" => "x.out", "o" => "s.y", "s/force" => "s/k.out")
    @test SimulationLink.named_signals(copy(m)) == SimulationLink.named_signals(m)

    @test_throws "already the name" name_signal!(m, "c.out", "o")
    @test_throws "cannot contain" name_signal!(m, "c.out", "a.b")
    @test_throws "connect it first" name_signal!(add!(m, "free", Constant(1)), "free.out", "a")
    @test_throws "is an input" name_signal!(m, "x.in", "a")
    name_signal!(m, "x.out", "")
    @test !haskey(m.signals, (3, 1))
end

@testset "comparing results" begin
    a, b = made([0, 1, 2], [0, 1, 2]), made([0, 0.5, 3], [0, 0.5, 6.0])
    d = compare_results(a, b, "a")
    @test d.time == [0, 1, 2] && d.difference ≈ [0, -0.6, -1.8]
    @test d.largest ≈ 1.8 && d.at == 2
    @test size(compare_results(a, b, "v").difference) == (3, 2)
    step = made([0, 1, 1, 2], [0, 0, 1, 1])
    @test compare_results(step, step, "a").largest == 0            # both sides of a jump
    @test_throws "2-element vector" compare_results(a, b, "a"; other = "v")
end

@testset "Plots recipe" begin
    r = made([0, 1], [0, 1])
    lines = RecipesBase.apply_recipe(Dict{Symbol, Any}(), r, "a", "v")
    @test [l.plotattributes[:label] for l in lines] == ["a", "v[1]", "v[2]"]
    @test lines[3].args == ([0, 1], [0, 2])
    @test_throws "name the signals" RecipesBase.apply_recipe(Dict{Symbol, Any}(), r)
end

@testset "a window for results" begin
    r = made([0, 1], [0, 1])
    s = plot_signals(
        ["one" => r, "two" => r], "a", "v.out"; layout = "separate", window = false)
    try
        @test s.plots == (; signals = ["a.out", "v.out"], layout = "separate")
        @test [run.name for run in s.runs] == ["one", "two"]
    finally
        close(s)
    end
    @test_throws "no signal named `b`" plot_signals(r, "b"; window = false)
    @test_throws "at least one result" plot_signals(Pair[]; window = false)
end

end
