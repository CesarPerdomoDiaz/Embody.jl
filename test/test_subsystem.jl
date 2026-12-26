module SubsystemTests

using SimulationLink, Test

function connect_all!(m, connections...)
    foreach(c -> connect!(m, c), connections)
    return m
end

# A PI controller, itself with a subsystem inside.
function controller()
    integral = Model("integral")
    add!(integral, "e", Inport())
    add!(integral, "x", Integrator())
    add!(integral, "k", Gain(2))
    add!(integral, "u", Outport())
    connect_all!(integral, "e.out" => "x.in", "x.out" => "k.in", "k.out" => "u.in")
    m = Model("pi")
    add!(m, "error", Inport())
    add!(m, "p", Gain(3))
    add!(m, "i", integral)
    add!(m, "sum", Sum("++"))
    add!(m, "command", Outport())
    return connect_all!(m, "error.out" => "p.in", "error.out" => "i.e",
        "p.out" => "sum.in1", "i.u" => "sum.in2", "sum.out" => "command.in")
end

function loop(add_controller!, input, output)
    m = Model("loop")
    add!(m, "ref", Constant(1))
    add!(m, "err", Sum("+-"))
    add_controller!(m)
    add!(m, "plant", TransferFunction([1], [1, 1]))
    add!(m, "scope", Scope())
    return connect_all!(m, "ref.out" => "err.in1", "plant.out" => "err.in2",
        "err.out" => input, output => "plant.in", "plant.out" => "scope.in")
end

nested() = loop(m -> add!(m, "c", controller()), "c.error", "c.command")

@testset "a subsystem changes no result" begin
    flat = loop("p.in", "sum.out") do m
        add!(m, "p", Gain(3))
        add!(m, "x", Integrator())
        add!(m, "k", Gain(2))
        add!(m, "sum", Sum("++"))
        connect_all!(m, "x.out" => "k.in", "p.out" => "sum.in1", "k.out" => "sum.in2")
    end
    connect!(flat, "err.out" => "x.in")
    a, b = simulate(flat; stop = 5), simulate(nested(); stop = 5)
    @test a.time == b.time && a["plant.out"] == b["plant.out"]
    @test b["c/i/x.out"] == a["x.out"]
    # Ports can be read as well, although they do not exist in the engine.
    @test b["c.command"] == b["c/sum.out"] == b["c/command.in"] == a["sum.out"]
    @test b["c.error"] == b["c/i.e"] == b["c/i/e.out"] == b["err.out"]
    @test "c/i/x" in execution_order(nested())
end

@testset "a subsystem is not a loop" begin
    # Only one path through the subsystem is direct, and the feedback uses the other.
    inner = Model("inner")
    add!(inner, "a", Inport())
    add!(inner, "b", Inport())
    add!(inner, "x", Integrator(1))
    add!(inner, "g", Gain(2))
    add!(inner, "y", Outport())
    add!(inner, "z", Outport())
    connect_all!(
        inner, "a.out" => "x.in", "x.out" => "y.in", "b.out" => "g.in", "g.out" => "z.in")
    m = Model("m")
    add!(m, "s", inner)
    add!(m, "n", Gain(-0.5))
    connect_all!(m, "s.y" => "s.b", "s.z" => "n.in", "n.out" => "s.a")
    @test simulate(m; stop = 1, reltol = 1e-9)["s.y"][end] ≈ exp(-1) atol = 1e-7
end

@testset "ports in the top diagram" begin
    for with_subsystem in (false, true)
        m = Model("m")
        add!(m, "u", Inport(size = (2,)))
        add!(m, "y", Outport(size = (2,)))
        add!(m, "g", Gain(2; size = (2,)))
        connect_all!(m, "u.out" => "g.in", "g.out" => "y.in")
        if with_subsystem
            inner = Model("inner")
            add!(inner, "a", Inport())
            add!(inner, "b", Outport())
            connect!(inner, "a.out" => "b.in")
            add!(m, "c", Constant(1))
            add!(m, "s", inner)
            add!(m, "top", Outport())
            connect_all!(m, "c.out" => "s.a", "s.b" => "top.in")
        end
        r = simulate(m; stop = 1)
        @test all(==(0), r["y.in"]) && (!with_subsystem || all(==(1), r["top.in"]))
    end
end

@testset "mistakes" begin
    inner = Model("inner")
    add!(inner, "u", Inport())
    add!(inner, "g", Gain(1))
    m = Model("m")
    add!(m, "c", Constant(1))
    add!(m, "s", inner)
    connect!(m, "c.out" => "s.u")
    @test_throws "s/g.in" simulate(m; stop = 1)
    connect!(inner, "u.out" => "g.in")      # `add!` copied the model
    @test_throws "s/g.in" simulate(m; stop = 1)

    # A wire that goes only through ports, and back.
    through = Model("through")
    add!(through, "u", Inport())
    add!(through, "y", Outport())
    connect!(through, "u.out" => "y.in")
    m = Model("m")
    add!(m, "s", through)
    add!(m, "g", Gain(1))
    connect_all!(m, "s.y" => "s.u", "s.y" => "g.in")
    @test_throws "algebraic loop" simulate(m; stop = 1)
    m = Model("m")
    add!(m, "s", through)
    add!(m, "g", Gain(1))
    connect_all!(m, "g.out" => "s.u", "s.y" => "g.in")
    @test_throws "algebraic loop" simulate(m; stop = 1)
    # A constant straight through.
    m = Model("m")
    add!(m, "c", Constant(4))
    add!(m, "s", through)
    add!(m, "o", Scope())
    connect_all!(m, "c.out" => "s.u", "s.y" => "o.in")
    @test simulate(m; stop = 1)["o.in"][end] == 4
end

end
