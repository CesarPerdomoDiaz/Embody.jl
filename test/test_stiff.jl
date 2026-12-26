module TestStiff

using SimulationLink, Test

function build(blocks, connections)
    m = Model("test")
    foreach(b -> add!(m, b...), blocks)
    foreach(c -> connect!(m, c), connections)
    return m
end

@testset "fast and slow parts" begin
    # An actuator 5000 times faster than the motion it drives.
    m = build(
        ["s" => Sine(), "f" => TransferFunction([5000], [1, 5000]), "x" => Integrator()],
        ["s.out" => "f.in", "f.out" => "x.in"])
    r = simulate(m; stop = 20, method = "stiff")
    a = 5000
    @test r["x.out"] ≈ (@. a / (1 + a^2) *
              (a * (1 - cos(r.time)) - sin(r.time) + (1 - exp(-a * r.time)) / a)) atol = 1e-5
    @test length(r.time) < 500 < 10_000 < length(simulate(m; stop = 20).time)

    # Robertson's chemical reaction, a standard test. Reference from Hairer and Wanner.
    f(e) = Formula(e; inputs = "a, b, c")
    m = build(
        ["a" => Integrator(1), "b" => Integrator(),
            "c" => Integrator(), "fa" => f("-0.04*a + 1e4*b*c"),
            "fb" => f("0.04*a - 1e4*b*c - 3e7*b^2"), "fc" => f("3e7*b^2 + 0*a*c")],
        [["$x.out" => "f$y.$x" for x in "abc" for y in "abc"];
         ["f$x.out" => "$x.in" for x in "abc"]])
    r = simulate(m; stop = 40, method = "stiff")
    @test r["a.out"][end] ≈ 0.7158270688 atol = 1e-5
    @test all(≈(1), r["a.out"] .+ r["b.out"] .+ r["c.out"])
end

@testset "events and samples" begin
    # A limit, a reset, a delay, a step and a sampled block in one model: both solvers agree.
    m = build(
        ["s" => Sine(frequency = 2), "sat" => Saturation(-0.5, 0.7),
            "x" => Integrator(; reset = "rising"), "p" => Step(time = 1.3),
            "d" => TimeDelay(0.25), "h" => ZeroOrderHold(0.1), "f" =>
                TransferFunction([1], [0.1, 1])],
        ["s.out" => "sat.in", "sat.out" => "x.in", "p.out" => "x.reset",
            "x.out" => "d.in", "d.out" => "h.in", "h.out" => "f.in"])
    stiff, usual = (simulate(m; stop = 4, method, reltol = 1e-8, abstol = 1e-10)
    for method in ("stiff", "variable"))
    for t in (0.7, 1.3, 2.0, 4.0), signal in ("x.out", "h.out", "f.out")

        at(r) = r[signal][findlast(<=(t), r.time)]
        t in stiff.time && t in usual.time && @test at(stiff) ≈ at(usual) atol = 1e-6
    end
    @test stiff["f.out"][end] ≈ usual["f.out"][end] atol = 1e-6
    @test asin(0.7) / 2 ≈ stiff.time[argmin(abs.(stiff.time .- asin(0.7) / 2))] atol = 1e-6

    # Endless switching finishes here too.
    m = build(["x" => Integrator(1), "s" => MathFunction("sign"), "k" => Gain(-1)],
        ["x.out" => "s.in", "s.out" => "k.in", "k.out" => "x.in"])
    r = simulate(m; stop = 2, method = "stiff")
    @test r.time[end] == 2 && abs(r["x.out"][end]) < 0.05 && length(r.time) < 10_000

    # Nothing to integrate.
    r = simulate(build(["t" => Clock(), "g" => Gain(2)], ["t.out" => "g.in"]); stop = 1, method = "stiff")
    @test r["g.out"] ≈ 2 .* r.time
end

@testset "choosing it" begin
    m = build(["x" => Integrator(1), "k" => Gain(-1)], [
        "x.out" => "k.in", "k.out" => "x.in"])
    @test_throws "unknown method `best`" simulate(m; stop = 1, method = "best")
    @test_throws "needs a `step`" simulate(m; stop = 1, method = "rk4")
    @test_throws "with a `step`" simulate(m; stop = 1, step = 0.1, method = "stiff")
    path = joinpath(mktempdir(), "m.toml")
    save_model(path, m)
    write(path,
        replace(read(path, String), r"\[simulation\][^\[]*" => "") *
        "\n[simulation]\nstop = 2\nsolver = \"stiff\"\n")
    from_file, direct = simulate(path),
    simulate(m; stop = 2, method = "stiff", maxstep = 2 / 500)
    @test from_file["x.out"] == direct["x.out"] !=
          simulate(m; stop = 2, maxstep = 2 / 500)["x.out"]
    @test simulate(path; method = "variable").time[end] == 2
end

end
