module FunctionTests

using SimulationLink, Test
using SimulationLink: inports, outports, compile, evaluate_outputs!

# The output of a block for constant inputs.
function result(b, inputs...; out = String(outports(b)[1].name))
    m = Model("t")
    add!(m, "b", b)
    for (p, v) in zip(inports(b), inputs)
        add!(m, "c_$(p.name)", Constant(v))
        connect!(m, "c_$(p.name).out" => "b.$(p.name)")
    end
    r = simulate(m; stop = 1)["b.$out"]
    return ndims(r) == 1 ? r[end] : r[end, ntuple(_ -> :, ndims(r) - 1)...]
end

double(u) = 2u
two(v, a) = (sum(v), [a, -a])

@testset "blocks" begin
    for b in (Clock(), Trigonometry("sin"), Trigonometry("atan2"; size = (2,)),
        MathFunction("log"), MathFunction("round"; size = (2,)),
        Abs(), Sqrt(size = (2,)), MinMax("max"; inputs = 3),
        DotProduct(4), CrossProduct(), Lookup1D([0, 1], [2, 3]),
        Lookup2D([0, 1], [0, 1, 2], [1 2 3; 4 5 6]), Selector([3, 1], 4), BusCreator("a[3], b"), BusSelector(
        "a[3], b[2,2], c", "c, a"),
        Formula("a * sin(b[2]) + t; a > 1 ? 1 : 0"; inputs = "a, b[2]"), JuliaFunction(double), ToWorkspace("x"),
        JuliaFunction(two; inputs = "v[3], a", outputs = "s, w[2]"))
        @test check_block(b)
    end
end

@testset "maths" begin
    @test result(Trigonometry("cos"), 1.0) == cos(1)
    @test result(Trigonometry("atan2"), 1.0, -1.0) == 3pi / 4
    @test isnan(result(Trigonometry("asin"), 2.0)) && isnan(result(Sqrt(), -1.0)) &&
          isnan(result(MathFunction("log"), -1.0))
    @test result(MathFunction("square"; size = (2,)), [2, -3]) == [4, 9]
    @test result(MathFunction("sign"), -4.0) == -1
    @test result(Abs(size = (2,)), [1, -2]) == [1, 2] && result(Sqrt(), 9.0) == 3
    @test result(MinMax("min"; inputs = 3), 3.0, 1.0, 2.0) == 1
    @test result(MinMax("max"; size = (2,)), [1, 5], [3, 4]) == [3, 5]
    @test result(DotProduct(), [1, 2, 3], [4, 5, 6]) == 32
    @test result(CrossProduct(), [1, 0, 0], [0, 1, 0]) == [0, 0, 1]
    @test result(CrossProduct(), [1, 2, 3], [4, 5, 6]) == [-3, 6, -3]
    @test_throws "unknown function `sine`" Trigonometry("sine")
    @test_throws "choose `min` or `max`" MinMax("mean")
end

@testset "tables" begin
    line(v; kw...) = result(Lookup1D([0, 1, 3], [10, 20, 0]; kw...), float(v))
    @test line.([0, 0.5, 1, 2, 3]) == [10, 15, 20, 10, 0]
    @test line.([-1, 4]) == [10, 0]
    @test line(-1; outside = "extrapolate") == 0 && line(4; outside = "extrapolate") == -10
    # Interpolation reproduces a function that is a straight line in each direction.
    x, y = [0, 1, 3], [-1, 2]
    f(a, b) = 1 + 2a - 3b + a * b
    for (a, b) in ((0, -1), (0.5, 0.5), (3, 2), (2, -0.25))
        @test result(Lookup2D(x, y, [f(i, j) for i in x, j in y]), float(a), float(b)) ≈
              f(a, b)
    end
    @test result(Lookup2D(x, y, [f(i, j) for i in x, j in y]), 9.0, 9.0) == f(3, 2)
    @test result(Lookup2D(x, y, [f(i, j) for i in x, j in y]; outside = "extrapolate"), 9.0, 9.0) ≈
          f(9, 9)
    @test_throws "x must increase" Lookup1D([0, 0], [1, 2])
    @test_throws "one value for each x" Lookup1D([0, 1], [1, 2, 3])
    @test_throws "must have 2 rows" Lookup2D([0, 1], [0, 1, 2], [1 2; 3 4; 5 6])
    @test_throws "choose `hold` or `extrapolate`" Lookup1D([0, 1], [1, 2]; outside = "guess")
end

@testset "selector and buses" begin
    @test result(Selector([3, 1], 4), [5, 6, 7, 8]) == [7, 5] &&
          result(Selector(2, 3), [5, 6, 7]) == 6
    @test_throws "whole numbers from 1 to 3" Selector(4, 3)

    signals = "position[3], attitude[2, 2], mass"
    m = Model("bus")
    add!(m, "p", Constant([1, 2, 3]))
    add!(m, "a", Constant([1 2; 3 4]))
    add!(m, "m", Constant(9))
    add!(m, "make", BusCreator(signals))
    add!(m, "take", BusSelector(signals, "mass, attitude"))
    foreach(c -> connect!(m, c),
        ("p.out" => "make.position", "a.out" => "make.attitude",
            "m.out" => "make.mass", "make.bus" => "take.bus"))
    r = simulate(m; stop = 1)
    @test r["take.mass"][end] == 9 && r["take.attitude"][end, :, :] == [1 2; 3 4]
    # Equal lengths are not enough: the names must match.
    add!(m, "other", BusSelector("velocity[3], attitude[2,2], mass"))
    @test_throws "bus signals" connect!(m, "make.bus" => "other.bus")
    add!(m, "g", Gain(1; size = (8,)))        # but a bus is still a vector
    @test connect!(m, "make.bus" => "g.in") === m

    @test_throws "has no signal `speed`" BusSelector("a, b", "speed")
    @test_throws "must be unique" BusCreator("a, a")
    @test_throws "cannot read the signal" BusCreator("a b")
    @test_throws "size of 0" BusCreator("a[0]")
    @test_throws "at least one signal" BusCreator(" ")
end

@testset "formula" begin
    @test result(Formula("0.5 * rho * V^2"; inputs = "rho, V"), 1.2, 10.0) == 60
    @test result(Formula("w[1]^2 + w[2]"; inputs = "w[2]"), [3, 4]) == 13
    @test result(Formula("R[2, 1]"; inputs = "R[2,2]"), [1 2; 3 4]) == 3
    @test result(Formula("u; -u; 2pi"), 3.0) == [3, -3, 2pi]
    @test [result(Formula("0 < u <= 2 && u != 1"), v) for v in (0.0, 1.0, 2.0, 3.0)] ==
          [0, 0, 1, 0]
    @test result(Formula("u > 0 || !(u < -5) ? min(u, 2, 7) : t"), 3.0) == 2
    @test result(Formula("t"), 0.0) ≈ 1
    @test isnan(result(Formula("sqrt(u) + u^0.5"), -1.0))
    @test_throws "unknown name `v`" Formula("v")
    @test_throws "`w` is not a scalar" Formula("w"; inputs = "w[2]")
    @test_throws "not an element" Formula("w[3]"; inputs = "w[2]")
    @test_throws "wrong number of arguments" Formula("sin(u, u, u)")
    @test_throws "formula" Formula("u +")
    @test_throws "empty" Formula("")
    # Nothing but arithmetic is possible.
    for text in ("run(`calc`)", "Base.exit()", "exit()", "u = 1",
        "begin; u; end; let x = 1; x end", "[u, u]", "(() -> u)()", "\"a\"",
        "@time u", "ccall(:abs, Cint, (Cint,), 1)", "eval(:u)", "u.x",
        "\$u", "sin(u...)", "sin(x = u)", "import Base")
        @test_throws ArgumentError Formula(text)
    end
end

@testset "Julia function" begin
    @test result(JuliaFunction(double), 4.0) == 8
    b = JuliaFunction(two; inputs = "v[3], a", outputs = "s, w[2]")
    @test result(b, [1, 2, 3], 5.0; out = "s") == 6 &&
          result(b, [1, 2, 3], 5.0; out = "w") == [5, -5]
    @test_throws "must return 2 values" result(JuliaFunction(double; outputs = "a, b"), 1.0)
    @test_throws "returned a 2-element vector for output `y`, which should be a scalar" result(
        JuliaFunction(u -> [u, u]), 1.0)
    @test_throws "returned a String" result(JuliaFunction(string), 1.0)
end

@testset "no allocation while running" begin
    m = Model("m")
    add!(m, "t", Clock())
    add!(m, "v", Gain(reshape([1, 2, 3], 3, 1)))
    add!(m, "one", Mux(1))
    add!(m, "f", Formula("a * sin(w[2]) + (a > 1 ? 1 : 0); t"; inputs = "a, w[3]"))
    add!(m, "x", CrossProduct())
    add!(m, "d", DotProduct())
    add!(m, "l", Lookup1D([0, 1], [1, 2]))
    add!(m, "bus", BusCreator("a, w[3]"))
    add!(m, "pick", BusSelector("a, w[3]", "w"))
    add!(m, "tr", Trigonometry("cos"))
    add!(m, "mm", MinMax())
    add!(m, "sw", Switch())
    add!(m, "lo", Logic())
    add!(m, "sel", Selector([1, 3], 3))
    add!(m, "j", JuliaFunction(double))
    add!(m, "cmp", Compare())
    add!(m, "dl", TimeDelay(0.3))
    add!(m, "rl", RateLimiter(-1, 1))
    for c in ("t.out" => "one.in1", "one.out" => "v.in", "t.out" => "f.a",
        "v.out" => "f.w", "v.out" => "x.in1", "v.out" => "x.in2", "x.out" => "d.in1",
        "v.out" => "d.in2", "d.out" => "l.in", "t.out" => "bus.a", "v.out" => "bus.w",
        "bus.bus" => "pick.bus", "t.out" => "tr.in",
        "tr.out" => "mm.in1", "t.out" => "mm.in2", "t.out" => "sw.in1",
        "tr.out" => "sw.control", "l.out" => "sw.in2",
        "sw.out" => "lo.in1", "t.out" => "lo.in2", "pick.w" => "sel.in",
        "lo.out" => "j.u", "j.y" => "cmp.in1", "t.out" => "cmp.in2",
        "t.out" => "dl.in", "dl.out" => "rl.in")
        connect!(m, c)
    end
    c = compile(m)
    bytes(c) = @allocated evaluate_outputs!(c, c.x, 0.5)
    bytes(c)
    @test bytes(c) == 0
end

end
