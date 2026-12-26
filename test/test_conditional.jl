module ConditionalTests

using SimulationLink, Test

connect_all!(m, connections...) = (foreach(c -> connect!(m, c), connections); m)

# A model with one input `u` and one output `y`, and some blocks between them.
function part(blocks, connections...)
    m = Model("part")
    add!(m, "u", Inport())
    foreach(b -> add!(m, b...), blocks)
    add!(m, "y", Outport())
    return connect_all!(m, connections...)
end
integral(x0 = 0.0) = part(["x" => Integrator(x0)], "u.out" => "x.in", "x.out" => "y.in")

# `inner` with a clock-like input and a control signal.
function with_control(inner, input, control; port = "enable", options...)
    m = Model("m")
    add!(m, "in", input)
    add!(m, "c", control)
    add!(m, "s", inner; options...)
    add!(m, "o", Scope())
    return connect_all!(m, "in.out" => "s.u", "c.out" => "s.$port", "s.y" => "o.in")
end

# A signal given by a function of time, whose jumps the solver is not told about.
struct OfTime <: AbstractBlock
    f::Function
end
SimulationLink.outports(::OfTime) = (Port(:out),)
SimulationLink.outputs!(y, b::OfTime, x, z, u, t) = (y[1][] = b.f(t); nothing)

# On from 1 to 2, from 3 to 4, and so on.
pulse() = OfTime(t -> -sin(pi * t))
# Read a result at any time, on a straight line between the steps.
function at(r, name, t)
    k = findlast(<=(t), r.time)
    k == length(r.time) && return r[name][k]
    share = (t - r.time[k]) / (r.time[k + 1] - r.time[k])
    return r[name][k] + share * (r[name][k + 1] - r[name][k])
end
SOLVERS = ((;), (; method = "stiff"), (; step = 0.01),
    (; step = 0.01, method = "euler"), (; step = 0.01, method = "heun"))

@testset "enabled: $states, $outputs, $solver" for states in ("held", "reset"),
    outputs in ("held", "reset"), solver in SOLVERS
    m = with_control(integral(5), Constant(2), pulse(); runs = "enabled", states, outputs)
    r = simulate(m; stop = 4, solver...)        # on from 1 to 2 and from 3 to 4
    fixed = haskey(solver, :step)
    allowed = fixed ? 0.05 : 1e-6
    off = outputs == "held" ? 7 : 0
    @test at(r, "s.y", 0.5) == 0                # it has not run yet
    @test at(r, "s.y", 1.5) ≈ 6 atol = allowed
    @test at(r, "s.y", 2.5) ≈ off atol = allowed
    @test at(r, "s/x.out", 2.5) ≈ 7 atol = allowed
    @test at(r, "s.y", 3.5) ≈ (states == "held" ? 8 : 6) atol = allowed
    @test r["s.y"] == r["s/y.in"] == r["o.in"]
    fixed || @test count(
        k -> r.time[k] == r.time[k - 1] &&
             isapprox(r.time[k], 3; atol = 1e-9), 2:length(r.time)) >= 1
end

@testset "held values are those from before a jump" for solver in SOLVERS
    # The input jumps at the moment the subsystem is switched off, and only a wire is inside.
    wire = part([], "u.out" => "y.in")
    m = with_control(wire, Step(; time = 1, before = 3, after = 9),
        Step(; time = 1, before = 1, after = 0); runs = "enabled")
    r = simulate(m; stop = 2, solver...)
    @test all(==(3), r["s.y"]) && r["in.out"][end] == 9
    # Both follow from the same signal, which has no jump: the time must be found.
    m = Model("m")
    add!(m, "t", Clock())
    add!(m, "half", Constant(0.505))
    add!(m, "later", Compare(">"))
    add!(m, "not", Logic("not"))
    add!(m, "s", wire; runs = "enabled")
    add!(m, "pick", Switch())
    add!(m, "a", Constant(3))
    add!(m, "b", Constant(9))
    connect_all!(m, "t.out" => "later.in1", "half.out" => "later.in2",
        "later.out" => "not.in1", "not.out" => "s.enable",
        "b.out" => "pick.in1", "later.out" => "pick.control", "a.out" => "pick.in2", "pick.out" => "s.u")
    @test all(==(3), simulate(m; stop = 1, solver...)["s.y"])
end

@testset "sampled blocks inside" begin
    counter = part(["sum" => Sum("++"), "z" => UnitDelay(0.1)], "u.out" => "sum.in1",
        "z.out" => "sum.in2", "sum.out" => "z.in", "sum.out" => "y.in")
    for (states, last) in (("held", 20), ("reset", 10))
        # Samples at 0.5 to 1.4, and at 2.5 to 3.4.
        m = with_control(counter, Constant(1),
            OfTime(t -> (t > 0.45 && t < 1.45) || (t > 2.45 && t < 3.45) ? 1 : 0);
            runs = "enabled", states)
        for solver in ((;), (; step = 0.05))
            r = simulate(m; stop = 4, solver..., maxstep = 0.05)
            @test at(r, "s.y", 0.3) == 0 && at(r, "s.y", 1.0) ≈ 6 &&
                  at(r, "s.y", 2) == 10 && r["s.y"][end] == last
        end
    end
end

@testset "blocks that remember times" begin
    # Inside, no time passes while it is off.
    limited = part(["l" => RateLimiter(-1, 1)], "u.out" => "l.in", "l.out" => "y.in")
    r = simulate(
        with_control(limited, Step(; time = 0.5, after = 10), OfTime(t -> cos(pi * t / 2)); runs = "enabled");
        stop = 4)
    @test at(r, "s.y", 2) ≈ 0.5 atol = 1e-6                 # off from 1 to 3
    @test r["s.y"][end] ≈ 1.5 atol = 1e-6
    late = part(["l" => TimeDelay(0.5)], "u.out" => "l.in", "l.out" => "y.in")
    m = with_control(late, Clock(), OfTime(t -> cos(pi * t / 2)); runs = "enabled")
    r = simulate(m; stop = 4, maxstep = 0.02)
    @test at(r, "s.y", 2) ≈ 0.5 atol = 1e-6
    @test at(r, "s.y", 3.25) ≈ 0.75 atol = 0.03             # still what came in before it was off
    @test r["s.y"][end] ≈ 3.5 atol = 1e-6
end

@testset "nested" begin
    # The inner one is on when t < 3, the outer one when 1 < t < 2 or t > 2.5.
    outer = Model("outer")
    add!(outer, "u", Inport())
    add!(outer, "inner_on", Inport())
    add!(outer, "x", Integrator())
    add!(outer, "y", Outport())
    add!(outer, "w", Outport())
    add!(outer, "s", integral(); runs = "enabled")
    connect_all!(outer, "u.out" => "s.u", "inner_on.out" => "s.enable",
        "s.y" => "y.in", "u.out" => "x.in", "x.out" => "w.in")
    m = Model("m")
    add!(m, "one", Constant(1))
    add!(m, "t", Clock())
    add!(m, "a", OfTime(t -> 3 - t))
    add!(m, "b", OfTime(t -> t < 2.25 ? (t-1)*(2-t) : t - 2.5))
    add!(m, "o", outer; runs = "enabled")
    connect_all!(m, "one.out" => "o.u", "a.out" => "o.inner_on", "b.out" => "o.enable")
    for solver in ((;), (; method = "stiff"), (; step = 0.001))
        r = simulate(m; stop = 4, solver...)
        @test r["o.y"][end] ≈ 1.5 atol = 2e-3
        @test r["o.w"][end] ≈ 2.5 atol = 2e-3
        @test at(r, "o.w", 2.4) ≈ 1 atol = 2e-3
    end
    # Enabling the outer one afresh resets the inner one too.
    m.blocks[m.numbers["o"]] = Subsystem(outer; runs = "enabled", states = "reset")
    r = simulate(m; stop = 4)
    @test r["o.y"][end] ≈ 0.5 atol = 1e-6
    @test r["o.w"][end] ≈ 1.5 atol = 1e-6
end

@testset "triggered: $edge" for (edge, times) in ("rising" => [1, 3], "falling" => [2, 4], "either" =>
    [1, 2, 3, 4])
    hold = part([], "u.out" => "y.in")
    count = part(["sum" => Sum("++"), "z" => UnitDelay(0)], "u.out" => "sum.in1",
        "z.out" => "sum.in2", "sum.out" => "z.in", "sum.out" => "y.in")
    for solver in SOLVERS
        allowed = haskey(solver, :step) ? 0.011 : 1e-9
        r = simulate(with_control(hold, Clock(), pulse(); port = "trigger", runs = edge); stop = 4.5, solver...)
        for t in 0.5:4.4
            @test at(r, "s.y", t) ≈ maximum(filter(<=(t), times); init = 0) atol = allowed
        end
        r = simulate(
            with_control(count, Constant(1), pulse(); port = "trigger", runs = edge);
            stop = 4.5, solver...)
        @test [at(r, "s.y", t) for t in 0.5:4.5] ==
              [Base.count(<=(t), times) for t in 0.5:4.5]
    end
end

@testset "triggered by samples" begin
    # A signal that changes at each sample: on at 0.1, off at 0.2, and so on.
    count = part(["sum" => Sum("++"), "z" => UnitDelay(0; x0 = 10)], "u.out" => "sum.in1",
        "z.out" => "sum.in2", "sum.out" => "z.in", "sum.out" => "y.in")
    m = with_control(count, Constant(1), Constant(0); port = "trigger", runs = "rising")
    add!(m, "z", UnitDelay(0.1))
    add!(m, "not", Logic("not"))
    delete!(m.sources, (m.numbers["s"], 2))
    connect_all!(m, "z.out" => "not.in1", "not.out" => "z.in", "z.out" => "s.trigger")
    @test simulate(m; stop = 1)["s.y"][end] == 15
    @test simulate(m; stop = 1, step = 0.05)["s.y"][end] == 15
    # On from the start is not an edge.
    m = with_control(count, Constant(1), Constant(1); port = "trigger", runs = "either")
    @test simulate(m; stop = 1)["s.y"][end] == 0
end

@testset "one part switches another on at the same moment" begin
    # The trigger stores the time, and that enables the integrator.
    m = Model("m")
    add!(m, "t", Clock())
    add!(m, "wave", pulse())
    add!(m, "one", Constant(1))
    add!(m, "i", integral(); runs = "enabled")
    add!(m, "s", part([], "u.out" => "y.in"); runs = "rising")
    connect_all!(m, "t.out" => "s.u", "wave.out" => "s.trigger",
        "s.y" => "i.enable", "one.out" => "i.u")
    for solver in ((;), (; method = "stiff"))
        r = simulate(m; stop = 2.5, solver...)
        @test r["i.y"][end] ≈ 1.5 atol = 1e-8
    end
end

@testset "operating points and linear models" begin
    lag = part(["g" => TransferFunction([3], [1, 2])], "u.out" => "g.in", "g.out" => "y.in")
    m(on) = with_control(lag, Inport(), Constant(on); runs = "enabled")
    p = trim(m(1); free = ["in.out"], targets = ["s.y" => 6])
    @test p["in.out"] ≈ 4
    r = simulate(m(1); from = p, stop = 1)
    @test all(≈(6), r["s.y"])
    l = linearise(m(1), "in.out", "s.y")
    @test l.A ≈ [-2;;] && (l.C * l.B) ≈ [3;;]
    @test all(iszero, linearise(m(0), "in.out", "s.y").D) &&
          isempty(linearise(m(0), "in.out", "s.y").A)
    # A run can go on from any moment, also one where the outputs are held.
    whole = with_control(
        integral(5), Constant(2), pulse(); runs = "enabled", states = "reset")
    for t in (0.5, 1.5, 2.5)
        p = operating_point(whole; time = t)
        rest = simulate(whole; from = p, start = t, stop = 2.9)
        @test rest["s.y"][end] ≈ 7 atol = 1e-6
    end
    @test operating_point(whole; time = 2.5)["s.y"] ≈ 7 atol = 1e-6
end

@testset "mistakes" begin
    @test_throws "runs" Subsystem(integral(); runs = "sometimes")
    inner = Model("inner")
    add!(inner, "enable", Inport())
    @test_throws "rename the Inport" Subsystem(inner; runs = "enabled")
    @test inner |> Subsystem isa Subsystem
    for (block, reason) in (
        Integrator() => "works continuously", RateLimiter(-1, 1) => "works continuously",
        TimeDelay(1) => "works continuously",
        UnitDelay(0.1) => "own sample time")
        m = with_control(part(["b" => block], "u.out" => "b.in", "b.out" => "y.in"),
            Constant(1), Constant(1); port = "trigger", runs = "rising")
        @test_throws "`s/b`" simulate(m; stop = 1)
        @test_throws reason simulate(m; stop = 1)
    end
    m = with_control(part(["b" => UnitDelay(0)], "u.out" => "b.in", "b.out" => "y.in"),
        Constant(1), Constant(1); runs = "enabled")
    @test_throws "only inside a triggered subsystem" simulate(m; stop = 1)
    m = with_control(integral(), Constant(1), Constant(1); runs = "enabled")
    delete!(m.sources, (m.numbers["s"], 2))
    @test_throws "s.enable" simulate(m; stop = 1)
    # Whether it runs cannot depend on what it then computes.
    connect!(m, "s.y" => "s.enable")
    @test_throws "algebraic loop" simulate(m; stop = 1)
end

end
