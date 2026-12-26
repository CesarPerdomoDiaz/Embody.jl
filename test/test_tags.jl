module TagTests

using SimulationLink, Test

connect_all!(m, connections...) = (foreach(c -> connect!(m, c), connections); m)

# A feedback loop, closed by a wire or by tags.
function loop(tags)
    m = Model("loop")
    add!(m, "ref", Constant(1))
    add!(m, "err", Sum("+-"))
    add!(m, "k", Gain(3))
    add!(m, "x", Integrator())
    connect_all!(m, "ref.out" => "err.in1", "err.out" => "k.in", "k.out" => "x.in")
    tags || return connect!(m, "x.out" => "err.in2")
    add!(m, "send", Goto("speed"))
    add!(m, "receive", From("speed"))
    add!(m, "scope", Scope())
    return connect_all!(m, "x.out" => "send.in", "receive.out" => "err.in2", "receive.out" => "scope.in")
end

@testset "a tag is the same as a wire" begin
    @test check_block(Goto("a")) && check_block(From("a"; size = (3,)))
    a, b = simulate(loop(false); stop = 2), simulate(loop(true); stop = 2)
    @test a.time == b.time && a["x.out"] == b["x.out"]
    @test b["receive.out"] == b["send.in"] == b["scope.in"] == a["x.out"]
    @test "receive" ∉ execution_order(loop(true)) && "send" ∉ execution_order(loop(true))
    p, q = linearise(loop(false), "ref.out", "x.out"),
    linearise(loop(true), "ref.out", "receive.out")
    @test p.A == q.A && p.B == q.B && p.C == q.C
    named = name_signal!(loop(true), "receive.out", "motor speed")
    @test simulate(named; stop = 1)["motor speed"] == simulate(named; stop = 1)["x.out"]
end

@testset "vectors, several receivers and chains" begin
    m = Model("chain")
    add!(m, "c", Constant([1, 2, 3]))
    add!(m, "g1", Goto("a"; size = (3,)))
    add!(m, "f1", From("a"; size = (3,)))
    add!(m, "g2", Goto("b"; size = (3,)))
    add!(m, "f2", From("b"; size = (3,)))
    add!(m, "f3", From("a"; size = (3,)))
    add!(m, "s", Sum("++"; size = (3,)))
    connect_all!(m, "c.out" => "g1.in", "f1.out" => "g2.in",
        "f2.out" => "s.in1", "f3.out" => "s.in2")
    @test simulate(m; stop = 1)["s.out"][end, :] == [2, 4, 6]
end

# A sender inside a subsystem, and a receiver outside and in another one.
function across(scope; options...)
    a = Model("a")
    add!(a, "t", Clock())
    add!(a, "send", Goto("time"; scope))
    connect!(a, "t.out" => "send.in")
    b = Model("b")
    add!(b, "receive", From("time"))
    add!(b, "out", Outport())
    connect!(b, "receive.out" => "out.in")
    m = Model("across")
    add!(m, "a", a; options...)
    add!(m, "b", b)
    add!(m, "x", Scope())
    add!(m, "f", From("time"))
    add!(m, "y", Scope())
    return connect_all!(m, "b.out" => "x.in", "f.out" => "y.in")
end

@testset "scope" begin
    r = simulate(across("global"); stop = 1)
    @test r["x.in"] == r["y.in"] == r["a/t.out"] && r["y.in"] ≈ r.time
    @test_throws "`b/receive`: no Goto block has the tag `time` in this diagram; to use `a/send` from here, set its scope to global" check_model(across("local"))

    # The nearest one is used.
    inner = Model("inner")
    add!(inner, "c", Constant(5))
    add!(inner, "g", Goto("v"))
    add!(inner, "f", From("v"))
    add!(inner, "o", Outport())
    connect_all!(inner, "c.out" => "g.in", "f.out" => "o.in")
    m = Model("near")
    add!(m, "c", Constant(1))
    add!(m, "g", Goto("v"; scope = "global"))
    add!(m, "s", inner)
    add!(m, "f", From("v"))
    add!(m, "sum", Sum("++"))
    connect_all!(m, "c.out" => "g.in", "s.o" => "sum.in1", "f.out" => "sum.in2")
    @test simulate(m; stop = 1)["sum.out"][end] == 6
end

@testset "from a subsystem that is not always on" begin
    for outputs in ("held", "reset")
        m = across("global"; runs = "enabled", outputs)
        add!(m, "on", Step(; time = 1, before = 1, after = 0))
        connect!(m, "on.out" => "a.enable")
        r = simulate(m; stop = 2, step = 0.1)
        @test r["y.in"][6] ≈ 0.5
        @test r["y.in"][end] ≈ (outputs == "held" ? 1 : 0) atol = 0.11
        @test r["y.in"] == r["x.in"]
    end
end

@testset "mistakes" begin
    @test_throws "cannot be blank" Goto(" ")
    @test_throws "single line" From("a\nb")
    @test_throws "`scope` must be one of" Goto("a"; scope = "all")
    m = Model("m")
    add!(m, "f", From("a"))
    add!(m, "s", Scope())
    connect!(m, "f.out" => "s.in")
    @test_throws "block `f`: no Goto block has the tag `a`" check_model(m)
    add!(m, "g", Goto("a"; size = (3,)))
    @test_throws "unconnected inputs: `g.in`" check_model(m)
    add!(m, "c", Constant([1, 2, 3]))
    connect!(m, "c.out" => "g.in")
    @test_throws "but the signal of `g` is" check_model(m)
    add!(m, "g2", Goto("a"; size = (3,)))
    connect!(m, "c.out" => "g2.in")
    @test_throws "`g2`: the tag `a` is also used by `g`" check_model(m)

    circle = Model("circle")
    add!(circle, "g", Goto("a"))
    add!(circle, "f", From("a"))
    connect!(circle, "f.out" => "g.in")
    @test_throws "a wire through Goto and From blocks leads back to itself" check_model(circle)
    direct = Model("direct")
    add!(direct, "k", Gain(2))
    add!(direct, "g", Goto("a"))
    add!(direct, "f", From("a"))
    connect_all!(direct, "k.out" => "g.in", "f.out" => "k.in")
    @test_throws "algebraic loop" check_model(direct)
end

@testset "model files" begin
    mktempdir() do folder
        path = joinpath(folder, "across.toml")
        save_model(path, across("global"))
        @test simulate(load_model(path); stop = 1)["y.in"][end] ≈ 1

        # Tags do not cross into another file.
        part = Model("part")
        add!(part, "f", From("v"))
        add!(part, "o", Outport())
        connect!(part, "f.out" => "o.in")
        add!(part, "c", Constant(7))
        add!(part, "g", Goto("v"; scope = "global"))
        connect!(part, "c.out" => "g.in")
        save_model(joinpath(folder, "part.toml"), part)
        m = Model("whole")
        add!(m, "p", ModelReference(joinpath(folder, "part.toml")))
        add!(m, "s", Scope())
        connect!(m, "p.o" => "s.in")
        add!(m, "c", Constant(1))
        add!(m, "g", Goto("v"; scope = "global"))
        connect!(m, "c.out" => "g.in")
        @test simulate(m; stop = 1)["s.in"][end] == 7
        add!(m, "p2", ModelReference(joinpath(folder, "part.toml")))
        add!(m, "s2", Scope())
        connect!(m, "p2.o" => "s2.in")
        @test simulate(m; stop = 1)["s2.in"][end] == 7
    end
end

@testset "in the editor" begin
    block(name, type; settings...) = Dict{String, Any}(
        "name" => name, "type" => type, (string(k) => v for (k, v) in settings)...)
    wire(from, to) = Dict{String, Any}("from" => from, "to" => to)
    doc = Dict{String, Any}("name" => "m",
        "blocks" => Any[block("c", "Constant"), block("g", "Goto"; tag = "v"),
            block("f", "From"; tag = "w"), block("s", "Scope")],
        "connections" => Any[wire("c.out", "g.in"), wire("f.out", "s.in")])
    found = only(SimulationLink.check_document(doc).problems)
    @test found.level == "error" && found.blocks == ["f"] &&
          occursin("no Goto block has the tag `w`", found.message)
    doc["blocks"][3]["tag"] = "v"
    @test isempty(SimulationLink.check_document(doc).problems)
    @test only(only(SimulationLink.describe_scopes(loop(true))).signals).label == "speed"
end

end
