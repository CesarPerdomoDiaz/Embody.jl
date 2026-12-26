module SampledTests

using SimulationLink, Test
using SimulationLink: common_ticks, sample_ticks, compile, set_due!, update_states!,
                      evaluate_outputs!

function build(blocks, connections)
    m = Model("test")
    foreach(b -> add!(m, b...), blocks)
    foreach(c -> connect!(m, c), connections)
    return m
end

# Values just after each sample, given the sample times.
at(r, name, times) = [r[name][findlast(==(t), r.time)] for t in times]
# The number of samples so far, at a recorded time, before and after a jump.
function samples_before_and_after(r, times)
    seen(k) = r.time[k] in times && k < length(r.time) && r.time[k + 1] == r.time[k]
    return [count(<=(r.time[k]), times) - seen(k) for k in eachindex(r.time)]
end

@testset "blocks" begin
    for b in (ZeroOrderHold(0.1), ZeroOrderHold(0.1; size = (2, 3)), UnitDelay(0.1), UnitDelay(1; x0 = [
        1, 2]))
        @test check_block(b)
    end
    @test_throws "sample period must be positive" ZeroOrderHold(0)
    @test_throws "sample period must be positive" UnitDelay(-1)
end

@testset "a hold gives an exact staircase" begin
    r = simulate(build(["t" => Clock(), "h" => ZeroOrderHold(0.1)], ["t.out" => "h.in"]); stop = 1)
    times = [k / 10 for k in 0:10]
    @test issubset(times, r.time)                  # exactly, with no rounding
    n = samples_before_and_after(r, times)
    @test r["h.out"] == times[max.(n, 1)]
    @test (first(r.time), last(r.time)) == (0.0, 1.0)
end

@testset "delays" begin
    # Two delays make two samples, whichever is added first: all states change together.
    blocks = [
        "t" => Clock(), "a" => UnitDelay(0.1; x0 = -1), "b" => UnitDelay(0.1; x0 = -2)]
    for order in ([1, 2, 3], [3, 2, 1])
        r = simulate(build(blocks[order], ["t.out" => "a.in", "a.out" => "b.in"]); stop = 0.5)
        times = [k / 10 for k in 0:5]
        @test at(r, "a.out", times) == [-1, 0, 0.1, 0.2, 0.3, 0.4]
        @test at(r, "b.out", times) == [-2, -1, 0, 0.1, 0.2, 0.3]
    end

    # A counter: a loop that is allowed because the delay breaks it.
    counter = build(["one" => Constant(1), "sum" => Sum("++"), "z" => UnitDelay(0.01)],
        ["one.out" => "sum.in1", "z.out" => "sum.in2", "sum.out" => "z.in"])
    r = simulate(counter; stop = 2)
    @test at(r, "z.out", [0, 0.01, 0.5, 2]) == [0, 1, 50, 200]
    @test simulate(counter; stop = 2)["z.out"] == r["z.out"]     # the model is not changed

    m = build(["c" => Constant([1 2; 3 4]), "z" => UnitDelay(1; x0 = zeros(2, 2))], ["c.out" => "z.in"])
    @test simulate(m; stop = 1)["z.out"][end, :, :] == [1 2; 3 4]
end

@testset "a sampled controller on a continuous system" begin
    # x' = -x + u with u = 3 (1 - x) held for T seconds has an exact solution:
    # x[k+1] = e^-T x[k] + (1 - e^-T) u[k].
    for T in (0.1, 0.25, 1 / 3)
        m = build(
            ["target" => Constant(1), "error" => Sum("+-"), "hold" => ZeroOrderHold(T),
                "k" => Gain(3), "plant" => StateSpace(-1, 1, 1)],
            ["target.out" => "error.in1",
                "plant.out" => "error.in2", "error.out" => "hold.in",
                "hold.out" => "k.in", "k.out" => "plant.in"])
        r = simulate(m; stop = 3, reltol = 1e-10, abstol = 1e-12)
        x, exact = 0.0, Float64[]
        for _ in 0:round(Int, 3 / T)
            push!(exact, x)
            x = exp(-T) * x + (1 - exp(-T)) * 3 * (1 - x)
        end
        times = [Float64(k * rationalize(T)) for k in 0:round(Int, 3 / T)]
        @test at(r, "plant.out", times) ≈ exact atol = 1e-9
        # Between samples too: x moves towards the held input.
        n = samples_before_and_after(r, times)
        @test r["plant.out"] ≈ [(k = max(n[i], 1); u = 3 * (1 - exact[k]);
                   u + (exact[k] - u) * exp(-(r.time[i] - times[k]))) for i in eachindex(n)] atol = 1e-9
    end
end

@testset "different rates stay aligned over a long run" begin
    m = build(
        ["t" => Clock(), "fast" => ZeroOrderHold(0.01), "slow" => ZeroOrderHold(1 / 30),
            "again" => ZeroOrderHold(0.05)],
        ["t.out" => "fast.in", "t.out" => "slow.in", "fast.out" => "again.in"])
    r = simulate(m; stop = 200, maxstep = 1)
    # At every shared sample, all hold exactly the same time.
    shared = [k / 10 for k in 0:2000]
    @test at(r, "fast.out", shared) == at(r, "slow.out", shared) ==
          at(r, "again.out", shared) == shared
    @test length(unique(r["fast.out"])) == 20_001 && length(unique(r["slow.out"])) == 6_001
end

@testset "samples and switches at the same time" begin
    # The sample sees the value after the step. 0.1 + 0.2 is one rounding later than 0.3.
    held(time) = simulate(
        build(["s" => Step(; time), "h" => ZeroOrderHold(0.1), "x" => Integrator()],
            ["s.out" => "h.in", "h.out" => "x.in"]);
        stop = 1)
    @test held(0.3)["x.out"][end] ≈ 0.7 atol = 1e-12
    @test held(0.1 + 0.2)["x.out"][end] ≈ 0.6 atol = 1e-12
    @test held(prevfloat(0.3))["x.out"][end] ≈ 0.7 atol = 1e-12
    @test held(0.31)["x.out"][end] ≈ 0.6 atol = 1e-12

    # The same, for a stop time next to a sample.
    r = simulate(build(["t" => Clock(), "h" => ZeroOrderHold(0.1)], ["t.out" => "h.in"]); stop = 0.1 +
                                                                                                 0.2)
    @test r.time[end] == 0.1 + 0.2 && r["h.out"][end] == 0.3
end

@testset "sampling starts with the run" begin
    m = build(["t" => Clock(), "h" => ZeroOrderHold(0.5)], ["t.out" => "h.in"])
    r = simulate(m; start = 2.2, stop = 4)
    @test unique(r["h.out"]) ≈ [2.2, 2.7, 3.2, 3.7]
    # A run shorter than one period still gets its first sample.
    @test all(==(0), simulate(m; stop = 0.1)["h.out"])
end

@testset "ticks" begin
    @test common_ticks([1 // 100, 1 // 30]) == (1 // 300, [3, 10])
    @test sample_ticks(1 // 10, [2, 3], 0.0, 0.7) ==
          ([0, 2, 3, 4, 6], [0, 0.2, 0.3, 0.4, 0.6])
    @test sample_ticks(1 // 1, Int[], 0.0, 1.0) == (Int[], Float64[])
    @test_throws "no practical common period" common_ticks([
        1 // 3_037_000_507, 1 // 3_037_000_493 // 1009])
    @test_throws "the limit is" simulate(
        build(["t" => Clock(), "h" => ZeroOrderHold(1e-9)], ["t.out" => "h.in"]); stop = 10)
end

@testset "running samples does not allocate" begin
    c = compile(build(
        ["c" => Constant([1, 2]), "h" => ZeroOrderHold(0.1; size = (2,)),
            "z" => UnitDelay(0.2; x0 = [0, 0])],
        ["c.out" => "h.in", "h.out" => "z.in"]))
    run(c) = (set_due!(c, 0); evaluate_outputs!(c, c.x, 0.0);
        update_states!(c); set_due!(c, nothing))
    bytes(c) = @allocated run(c)
    bytes(c)
    @test bytes(c) == 0
end

end
