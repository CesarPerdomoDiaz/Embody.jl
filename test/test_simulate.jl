module SimulateTests

using JuliaLink, Test
using JuliaLink: compile, evaluate_derivatives!

function build(blocks, connections)
    m = Model("test")
    foreach(b -> add!(m, b...), blocks)
    foreach(c -> connect!(m, c), connections)
    return m
end

ramp(step) = build(["step" => step, "x" => Integrator(), "scope" => Scope()],
    ["step.out" => "x.in", "x.out" => "scope.in"])

decay(; rate = -1, x0 = 1) = build(["x" => Integrator(x0), "k" => Gain(rate)],
    ["x.out" => "k.in", "k.out" => "x.in"])

# Two inputs added together.
struct Add <: AbstractBlock end
JuliaLink.inports(::Add) = (Port(:a), Port(:b))
JuliaLink.outports(::Add) = (Port(:out),)
JuliaLink.outputs!(y, ::Add, x, z, u, t) = (y[1][] = u[1][] + u[2][]; nothing)

struct Square <: AbstractBlock end
JuliaLink.inports(::Square) = (Port(:in),)
JuliaLink.outports(::Square) = (Port(:out),)
JuliaLink.outputs!(y, ::Square, x, z, u, t) = (y[1][] = u[1][]^2; nothing)

struct Clock <: AbstractBlock end
JuliaLink.outports(::Clock) = (Port(:out),)
JuliaLink.outputs!(y, ::Clock, x, z, u, t) = (y[1][] = t; nothing)

struct Sampled <: AbstractBlock end
JuliaLink.sample_time(::Sampled) = Periodic(0.1)

@testset "Step and Scope" begin
    @test check_block(Step())
    @test check_block(Step(before = [0, 0], after = [1, 2]))
    @test check_block(Scope(size = (3,)))
    @test_throws "different sizes" Step(before = 0, after = [1, 2])
    @test_throws "finite" Step(time = Inf)
end

@testset "a step into an integrator gives a ramp" begin
    for time in (1.0, 1 / 3, 0.7123)
        r = simulate(ramp(Step(; time, after = 2)); stop = 5)
        @test r["scope.in"] ≈ 2 .* max.(r.time .- time, 0) atol = 1e-12
        @test r["scope.in"] == r["x.out"]
        @test (first(r.time), last(r.time)) == (0.0, 5.0)
        @test issorted(r.time)

        # The jump is recorded exactly on time, from both sides.
        at = findall(==(time), r.time)
        @test length(at) == 2
        @test r["step.out"][at] == [0, 2]
        @test maximum(diff(r.time)) <= 0.1 + 1e-12
    end
end

@testset "steps at the edges of the run" begin
    @test simulate(ramp(Step(time = 0)); stop = 2)["x.out"][end] ≈ 2
    @test simulate(ramp(Step(time = -1)); stop = 2)["x.out"][end] ≈ 2
    @test simulate(ramp(Step(time = 9)); stop = 2)["x.out"][end] == 0
    r = simulate(ramp(Step(time = 2)); stop = 2)
    @test r["x.out"][end] == 0
    @test r["step.out"][end-1:end] == [0, 1]
    @test simulate(ramp(Step(time = 3)); start = 2, stop = 5)["x.out"][end] ≈ 2
end

@testset "several steps" begin
    m = build(["s1" => Step(time = 1), "s2" => Step(time = 2.5, after = -3),
            "sum" => Add(), "x" => Integrator()],
        ["s1.out" => "sum.a", "s2.out" => "sum.b", "sum.out" => "x.in"])
    r = simulate(m; stop = 4)
    exact = @. max(r.time - 1, 0) - 3 * max(r.time - 2.5, 0)
    @test r["x.out"] ≈ exact atol = 1e-12
end

@testset "exponential decay" begin
    r = simulate(decay(); stop = 5)
    @test r["x.out"] ≈ exp.(-r.time) atol = 1e-6
    tight = simulate(decay(); stop = 5, reltol = 1e-11, abstol = 1e-13)
    @test tight["x.out"] ≈ exp.(-tight.time) atol = 1e-10
end

@testset "first-order lag driven by a step" begin
    # x' = u - x, with u stepping at an awkward time: checks the solver restart.
    m = build(["u" => Step(time = 1 / 3), "sum" => Add(), "x" => Integrator(), "k" => Gain(-1)],
        ["u.out" => "sum.a", "k.out" => "sum.b", "sum.out" => "x.in", "x.out" => "k.in"])
    r = simulate(m; stop = 4, reltol = 1e-10, abstol = 1e-12)
    exact = [t < 1 / 3 ? 0.0 : 1 - exp(-(t - 1 / 3)) for t in r.time]
    @test r["x.out"] ≈ exact atol = 1e-9
end

@testset "oscillator, whatever order blocks are added in" begin
    blocks = ["v" => Integrator(0), "x" => Integrator(1), "k" => Gain(-4)]
    connections = ["v.out" => "x.in", "x.out" => "k.in", "k.out" => "v.in"]
    for order in ([1, 2, 3], [3, 2, 1], [2, 3, 1])
        r = simulate(build(blocks[order], connections); stop = 10)
        @test r["x.out"] ≈ cos.(2 .* r.time) atol = 1e-4
    end
end

@testset "vector and matrix signals" begin
    x0 = [1.0 2.0; 3.0 4.0]
    m = build(["x" => Integrator(x0), "k" => Gain(-1; size = (2, 2))],
        ["x.out" => "k.in", "k.out" => "x.in"])
    r = simulate(m; stop = 1)
    @test size(r["x.out"]) == (length(r.time), 2, 2)
    @test r["x.out"][1, :, :] == x0
    @test r["x.out"][end, :, :] ≈ x0 .* exp(-1) atol = 1e-5

    m = build(["s" => Step(before = [0, 0], after = [1, 2]), "x" => Integrator([0, 0])],
        ["s.out" => "x.in"])
    @test simulate(m; stop = 3)["x.out"][end, :] ≈ [2, 4]
end

@testset "a model without states" begin
    r = simulate(build(["t" => Clock(), "g" => Gain(3)], ["t.out" => "g.in"]); stop = 2)
    @test r["g.out"] ≈ 3 .* r.time
    @test length(r.time) > 50
end

@testset "a run leaves the model unchanged" begin
    m = decay()
    @test simulate(m; stop = 2)["x.out"] == simulate(m; stop = 2)["x.out"]
end

@testset "results" begin
    r = simulate(decay(); stop = 1)
    @test keys(r) == ["k.in", "k.out", "x.in", "x.out"]
    @test_throws "no signal named `y.out`; the result has `k.in`" r["y.out"]
    @test occursin("from 0.0 to 1.0 s", sprint(show, r))
end

@testset "errors" begin
    @test_throws "`stop` must be later" simulate(decay(); stop = 0)
    @test_throws "`stop` must be later" simulate(decay(); stop = Inf)
    @test_throws "`maxstep` must be positive" simulate(decay(); stop = 1, maxstep = 0)
    @test_throws "unconnected inputs" simulate(build(["x" => Integrator()], []); stop = 1)
    @test_throws "`s` is periodic" simulate(build(["s" => Sampled()], []); stop = 1)

    # x' = x^2 from 1 reaches infinity at t = 1.
    blowup = build(["x" => Integrator(1), "sq" => Square()],
        ["x.out" => "sq.in", "sq.out" => "x.in"])
    @test_throws "simulation failed at t = " simulate(blowup; stop = 2)
end

@testset "evaluating a model does not allocate" begin
    bytes(dx, c, x) = @allocated evaluate_derivatives!(dx, c, x, 0.5)
    matrix_model = build(["x" => Integrator(ones(3, 3)), "k" => Gain(ones(3, 3); size = (3, 3))],
        ["x.out" => "k.in", "k.out" => "x.in"])
    for m in (ramp(Step()), matrix_model)
        c = compile(m)
        dx, x = zero(c.x), copy(c.x)
        bytes(dx, c, x)
        @test bytes(dx, c, x) == 0
    end
end

end
