module ModelFileTests

using JuliaLink, Test
using JuliaLink: LIBRARY, parse_document, format_document, build_model, document

function pid_like()
    m = Model("everything \"quoted\"")
    add!(m, "ref", Step(time = 0.5, after = 2))
    add!(m, "wave", Sine(amplitude = 0.1, frequency = 7))
    add!(m, "err", Sum("+-+"))
    add!(m, "k", Gain(5))
    add!(m, "sat", Saturation(-Inf, 4))
    add!(m, "tf", TransferFunction([1], [0.5, 1]))
    add!(m, "mux", Mux(2))
    add!(m, "mat", Gain([1 2; 3 4; 5 6]))
    add!(m, "x", Integrator([1, 2, 3]))
    add!(m, "split", Demux((2,), ()))
    add!(m, "bias", Constant(3))
    add!(m, "ratio", Product("*/"))
    add!(m, "scope", Scope(size = (3,)))
    for c in ("ref.out" => "err.in1", "tf.out" => "err.in2", "wave.out" => "err.in3",
            "err.out" => "k.in", "k.out" => "sat.in", "sat.out" => "tf.in",
            "tf.out" => "mux.in1", "ref.out" => "mux.in2", "mux.out" => "mat.in",
            "mat.out" => "x.in", "x.out" => "split.in", "x.out" => "scope.in",
            "split.out2" => "ratio.in1", "bias.out" => "ratio.in2")
        connect!(m, c)
    end
    return m
end

@testset "a saved model gives identical results" begin
    m = pid_like()
    @test Set(typeof(b).name.wrapper for b in m.blocks) == Set(t.type for t in LIBRARY)
    path = joinpath(mktempdir(), "model.toml")
    save_model(path, m)
    copy = load_model(path)
    @test (copy.name, copy.names, copy.sources) == (m.name, m.names, m.sources)
    a, b = simulate(m; stop = 2), simulate(copy; stop = 2)
    @test a.time == b.time && a.values == b.values

    # Saving again changes nothing, so files stay stable in Git.
    again = joinpath(dirname(path), "again.toml")
    save_model(again, copy)
    @test read(again, String) == read(path, String)
end

@testset "editor data survives" begin
    text = """
    format_version = 1
    name = "t"

    [simulation]
    stop = 4.0

    [variables]
    K = [1.0, 2.0]

    [[blocks]]
    name = "g"
    type = "Constant"
    value = { param = "K" }

    [layout.g]
    x = 10
    y = 20
    flipped = true
    """
    @test format_document(parse_document(text)) == text
end

header = "format_version = 1\n"
gain(rest) = header * "[[blocks]]\nname = \"g\"\ntype = \"Gain\"\n" * rest

function load(text; variables...)
    path = joinpath(mktempdir(), "m.toml")
    write(path, text)
    return load_model(path; variables...)
end

@testset "variables" begin
    text = gain("k = { param = \"K\" }\n[variables]\nK = 3\n")
    @test load(text).blocks[1].k == 3
    @test load(text; K = 7).blocks[1].k == 7
    @test_throws "no variable `Q`" load(text; Q = 1)
    @test_throws "there is no variable named `J`" load(gain("k = { param = \"J\" }\n"))
    @test load(gain("k = { param = \"J\" }\n"); J = 4).blocks[1].k == 4
end

@testset "workspace variables" begin
    workspace = Module(:Workspace)
    set(code) = Core.eval(workspace, Meta.parse(code))
    path = joinpath(mktempdir(), "m.toml")
    gain_of(setting; kw...) = (write(path, gain(setting)); load_model(path, workspace; kw...).blocks[1].k)

    set("K = 5"); set("A = [1 2; 3 4]"); set("v = 1:3"); set("third = 1//3"); set("words = \"hi\"")
    @test gain_of("k = { param = \"K\" }\n") == 5
    set("K = 6")
    @test gain_of("k = { param = \"K\" }\n") == 6
    @test gain_of("k = { param = \"A\" }\n") == [1 2; 3 4]
    @test gain_of("k = { param = \"third\" }\n") ≈ 1 / 3
    @test gain_of("k = { param = \"pi\" }\n") ≈ pi
    # The call wins over the file, and the file over the workspace.
    own = "k = { param = \"K\" }\n[variables]\nK = 3\n"
    @test gain_of(own) == 3
    @test gain_of(own; K = 9) == 9
    @test gain_of("k = { param = \"K\" }\n"; K = 9) == 9

    @test_throws "`words` in the Julia workspace is a String" gain_of("k = { param = \"words\" }\n")
    @test_throws "in the model or the Julia workspace" gain_of("k = { param = \"none\" }\n")
    @test_throws "there is no variable named `K`" load_model((write(path, gain("k = { param = \"K\" }\n")); path), nothing)

    # A model keeps its values when the workspace array changes.
    m = (write(path, gain("k = { param = \"A\" }\n")); load_model(path, workspace))
    set("A[1, 1] = 100")
    @test m.blocks[1].k[1, 1] == 1
end

@testset "mistakes are explained" begin
    @test_throws "not a valid model file" load("a = = 1")
    @test_throws "no `format_version`" load("name = \"x\"")
    @test_throws "newer version is needed" load("format_version = 99")
    @test_throws "unknown block type `Gian`" load(header * "[[blocks]]\nname = \"g\"\ntype = \"Gian\"\n")
    @test_throws "has no setting `gain`; it has `k`, `size`" load(gain("gain = 2\n"))
    @test_throws "setting `k`: expected a number" load(gain("k = \"run(`calc`)\"\n"))
    @test_throws "rows of equal length" load(gain("k = [[1, 2], [3]]\n"))
    @test_throws "wrong kind of value" load(header * "[[blocks]]\nname=\"s\"\ntype=\"Sine\"\nphase=[1, 2]\n")
    @test_throws "has no name" load(header * "[[blocks]]\ntype = \"Gain\"\n")
    @test_throws "must be a list" load(header * "blocks = 3\n")
    @test_throws "whole number" load(header * "[[blocks]]\nname=\"m\"\ntype=\"Mux\"\ninputs=1000000000\n")

    # Everything wrong is listed at once.
    e = try load(gain("k = true\n") * "[[blocks]]\nname=\"g\"\ntype=\"Scope\"\n" *
        "[[connections]]\nfrom=\"a.out\"\nto=\"b.in\"\n") catch e; e end
    @test occursin("got true", e.msg) && occursin("no block named `a`", e.msg)
end

@testset "a connection to a broken block is not a second mistake" begin
    doc = parse_document(gain("k = true\n") * "[[blocks]]\nname=\"s\"\ntype=\"Scope\"\n" *
        "[[connections]]\nfrom=\"g.out\"\nto=\"s.in\"\n")
    _, problems = build_model(doc)
    @test length(problems) == 1 && problems[1].block == "g"
end

struct Unregistered <: AbstractBlock end

@testset "registering blocks" begin
    m = Model("m")
    add!(m, "u", Unregistered())
    @test_throws "see `register_block!`" document(m)
    @test_throws "already registered" register_block!(Gain; category = "", summary = "", build = Gain, values = b -> ())
    @test_throws "cannot be called `type`" Setting("type", :number, 1, "")
end

end
