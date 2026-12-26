module LineariseTests

using SimulationLink, Test
using LinearAlgebra: eigvals, exp, I
using SimulationLink: is_stable

function build(blocks, connections)
    m = Model("test")
    foreach(b -> add!(m, b...), blocks)
    foreach(c -> connect!(m, c), connections)
    return m
end
near(a, b) = size(a) == size(b) && isapprox(a, b; atol = 1e-9)

@testset "a linear block is returned unchanged" begin
    A, B, C, D = [0 1; -2 -3.5], [1 0.5; 0 1], [1 0; 0 1; 1 1], [0 0; 0 0; 0 2]
    m = build(
        [
            "u" => Inport(size = (2,)), "s" => StateSpace(A, B, C, D), "y" =>
                Outport(size = (3,))],
        ["u.out" => "s.in", "s.out" => "y.in"])
    l = linearise(m)
    @test near(l.A, A) && near(l.B, B) && near(l.C, C) && near(l.D, D)
    @test l.states == ["s[1]", "s[2]"] && l.inputs == ["u.out[1]", "u.out[2]"] &&
          l.outputs[3] == "y.in[3]"
    @test l.period == 0 && isempty(l.notes) && is_stable(l)
    @test sort(real(l.poles)) ≈ sort(real(eigvals(A)))
    # It can go back into a diagram.
    @test StateSpace(l).A ≈ A
end

@testset "a pendulum about two angles" begin
    m = build(
        ["u" => Inport(), "sum" => Sum("+-"), "rate" => Integrator(),
            "angle" => Integrator(), "sin" => Trigonometry("sin"), "y" => Outport()],
        ["u.out" => "sum.in1", "sin.out" => "sum.in2", "sum.out" => "rate.in",
            "rate.out" => "angle.in", "angle.out" => "sin.in", "angle.out" => "y.in"])
    for angle in (0.0, 0.7, 3.0)
        l = linearise(m; at = trim(m; free = ["u.out"], targets = ["angle.out" => angle]))
        @test l.states == ["rate", "angle"]
        @test near(l.A, [0 -cos(angle); 1 0]) && near(l.B, [1; 0;;]) && near(l.C, [0 1]) &&
              near(l.D, [0;;])
        @test !is_stable(l)
    end
end

@testset "closed and open loop" begin
    # An integrator with gain 5 around it.
    m = build(["r" => Constant(1), "e" => Sum("+-"), "k" => Gain(5), "x" => Integrator()],
        ["r.out" => "e.in1", "x.out" => "e.in2", "e.out" => "k.in", "k.out" => "x.in"])
    closed = linearise(m, "r.out", "x.out")
    @test near(closed.A, [-5;;]) && near(closed.B, [5;;])
    # A change added to the wire goes round the loop.
    @test near(linearise(m, "k.out", "x.out").A, [-5;;])
    plant = linearise(m, "k.out", "x.out"; open_loop = true)
    @test near(plant.A, [0;;]) && near(plant.B, [1;;]) && !is_stable(plant)
    @test linearise(m, "x.in", "x.out"; open_loop = true).A == plant.A      # an input port names its wire
    around = linearise(m, "e.out", "x.out"; open_loop = true)
    @test near(around.A, [0;;]) && near(around.B, [5;;])
end

@testset "a sampled controller on a continuous plant" begin
    # x' = -x + u, with u = 3 (r - x) held for T.
    T = 0.1
    m = build(
        ["r" => Constant(1), "e" => Sum("+-"), "h" => ZeroOrderHold(T),
            "k" => Gain(3), "x" => StateSpace(-1, 1, 1)],
        ["r.out" => "e.in1", "x.out" => "e.in2",
            "e.out" => "h.in", "h.out" => "k.in", "k.out" => "x.in"])
    l = linearise(m, "r.out", "x.out")
    a, b = exp(-T), 1 - exp(-T)
    @test l.period == T && l.states == ["x"]
    @test near(l.A, [a - 3b;;]) && near(l.B, [3b;;]) && near(l.C, [1;;]) && near(l.D, [0;;])
    # An input that acts between samples is taken as constant over the period.
    d = linearise(m, "k.out", "x.out")
    @test near(d.A, [a - 3b;;]) && near(d.B, [b;;])

    # Purely sampled: the discrete matrices come back.
    m = build(
        ["u" => Inport(),
            "f" => DiscreteStateSpace([0.5 0.1; 0 0.9], [1, 2], [1 0], 0.3, 0.2),
            "z" => UnitDelay(0.2), "y" => Outport()],
        ["u.out" => "f.in", "f.out" => "z.in", "z.out" => "y.in"])
    l = linearise(m)
    @test near(l.A, [0.5 0.1 0; 0 0.9 0; 1 0 0]) && near(l.B, [1; 2; 0.3;;]) &&
          near(l.C, [0 0 1])
    @test StateSpace(l) isa DiscreteStateSpace

    m = build(
        ["u" => Inport(), "a" => ZeroOrderHold(0.1),
            "b" => ZeroOrderHold(0.2), "y" => Outport()],
        ["u.out" => "a.in", "a.out" => "b.in", "b.out" => "y.in"])
    @test_throws "different periods" linearise(m)
end

@testset "predicts what the full model does" begin
    demo = load_model(joinpath(pkgdir(SimulationLink), "examples", "digital_motor_control.toml"))
    p = trim(demo; time = 2)
    l = linearise(demo, "load.out", ["motor.speed", "controller.voltage"]; at = p)
    @test is_stable(l) && length(l.states) == 3
    # Change the load slightly at a sample, and compare every later sample.
    doc = SimulationLink.document(demo)
    push!(only(b for b in doc["blocks"] if b["name"] == "load"),
        "before" => 0.2, "after" => 0.21, "time" => 2.0)
    changed, problems = SimulationLink.build_model(doc)
    @test isempty(problems)
    r = simulate(changed; from = trim(changed; time = 1.9), start = 1.9,
        stop = 2.5, reltol = 1e-10, abstol = 1e-11)
    x = zeros(3)
    for k in 0:40
        i = findlast(t -> abs(t - (2 + k / 100)) < 1e-9, r.time)
        y = l.C * x + l.D * [0.01]
        @test r["motor.speed"][i] - 100 ≈ y[1] atol = 1e-6
        @test r["controller.voltage"][i] - 12.1 ≈ y[2] atol = 1e-6
        x = l.A * x + l.B * [0.01]
    end
end

@testset "switches, limits and delays" begin
    through(b; at = nothing, value = 0.0) = linearise(
        build(["u" => Constant(value), "b" => b, "y" => Outport()],
            ["u.out" => "b.in", "b.out" => "y.in"]),
        "u.out",
        "y.in";
        at)
    @test through(Saturation(-1, 1)).D ≈ [1;;] &&
          through(Saturation(-1, 1); value = 2).D == [0;;]
    @test through(Abs(); value = -2).D ≈ [-1;;]
    @test isempty(through(Abs(); value = -2).notes)
    @test occursin("switches", only(through(Saturation(-1, 1); value = 1).notes))
    @test through(Lookup1D([0, 1, 2], [0, 1, 5]); value = 1.5).D ≈ [4;;]
    @test through(MathFunction("exp"); value = 1.3).D ≈ [exp(1.3);;]
    # Close to a switch, but not at it.
    @test isempty(through(Abs(); value = 1e-4).notes) &&
          through(Abs(); value = 1e-4).D ≈ [1;;]
    @test through(RateLimiter(-1, 1)).D ≈ [1;;]

    l = through(TimeDelay(0.2))
    G(w) = only(l.C * ((im * w * I - l.A) \ l.B) + l.D)
    for w in (0.1, 1, 3)
        @test G(w) ≈ exp(-0.2im * w) atol = 0.01
    end
    @test occursin("delays", only(l.notes))
end

@testset "unconnected states are left out, and said so" begin
    m = build(
        ["u" => Inport(), "x" => StateSpace(-1, 1, 1), "y" => Outport(),
            "c" => Constant(1), "other" => Integrator()],
        ["u.out" => "x.in", "x.out" => "y.in", "c.out" => "other.in"])
    l = linearise(m)
    @test l.states == ["x"] && occursin("other", only(l.notes))
    @test occursin(r"  Poles .*\n.*\n  -1 "s, sprint(show, MIME("text/plain"), l))
    @test_throws "there is no input or no output" linearise(build(["c" => Constant(1)], []))
    @test_throws "no signal named" linearise(m, "u.oops", "x.out")
    @test_throws "at least one" linearise(m, String[], "x.out")
end

end
