module ExpressionTests

using SimulationLink, Test
using SimulationLink: evaluate_expression, expression_names, parse_document,
                      format_document, NotDefined

function value(text; variables...)
    evaluate_expression(
        text, name -> get(Dict(string(k) => v for (k, v) in variables), name, NotDefined()))
end

@testset "values" begin
    @test value("2*pi*f"; f = 3) ≈ 6pi
    @test value("1/2e3") == 0.0005
    @test value("[wn^2, 2*z*wn; 0, 1]"; wn = 2, z = 0.5) == [4 2; 0 1]
    @test value("[1 -2]") == [1, -2]
    @test value("[atan2(1, 1), 2; 3, f]"; f = 1) ≈ [pi/4 2; 3 1]
    @test value("-A' * 2"; A = [1.0 2; 3 4]) == [-2 -6; -4 -8]
    @test value("A[1, 2]"; A = [1.0 2; 3 4]) == 2
    @test value("[1, 2] .^ 2") == [1, 4]
    @test expression_names("[wn^2, sin(z)]") == Set(["wn", "z"])
end

@testset "what is refused" begin
    for (text, message) in ("run(1)" => "unknown function `run`", "f +" => "cannot read",
        "x" => "no variable named `x`", "`ls`" => "only arithmetic", "a = 1" => "only arithmetic",
        "[1, 2] * [1, 2]" => "cannot multiply", "" => "empty")
        @test_throws message value(text)
    end
end

@testset "in a model file" begin
    text = """
    format_version = 1
    name = "t"

    [variables]
    f = 2

    [[blocks]]
    name = "s"
    type = "Sine"
    frequency = { expr = "2 * f" }

    [[blocks]]
    name = "g"
    type = "Gain"
    k = { expr = "[1, f; 0, 1]" }
    """
    path = joinpath(mktempdir(), "t.toml")
    write(path, text)
    model = load_model(path)
    @test model.blocks[1].frequency == 4
    @test model.blocks[2].k == [1 2; 0 1]
    doc = parse_document(text)
    @test parse_document(format_document(doc)) == doc
    write(path, replace(text, "2 * f" => "2 * unknown"))
    @test_throws "no variable named `unknown`" load_model(path)
    write(path, replace(text, "2 * f" => "exit(f)"))
    @test_throws "unknown function `exit`" load_model(path)
end

end
