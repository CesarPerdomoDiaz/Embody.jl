module LiveModelTests

# A model of the workspace in the editor, where changes go both ways, and what a model remembers of it.
using SimulationLink, Test
import HTTP, JSON
using SimulationLink: start_editor

function call(s, action, body = Dict())
    r = HTTP.post("http://127.0.0.1:$(HTTP.port(s.server))/api/$action",
        ["Content-Type" => "application/json"],
        JSON.json(merge(Dict{String, Any}("token" => s.token), body)); status_exception = false)
    return JSON.parse(String(r.body); dicttype = Dict{String, Any})
end
# What the page sends after a change, with the number of the version that it has.
check(s, doc, number) = call(s, "check", Dict("document" => doc, "drawing" => number))
changes(s, number) = call(s, "changes", Dict("drawing" => number))
setting(doc, name) = only(b for b in doc["blocks"] if b["name"] == name)

struct Odd <: AbstractBlock end
SimulationLink.outports(::Odd) = (Port(:out),)

workspace = Module(:Workspace)
Core.eval(workspace, :(Kp = 6))

function loop()
    m = Model("loop")
    add!(m, "u", Constant(1))
    add!(m, "g", Gain(2))
    add!(m, "x", Integrator())
    connect!(m, "u.out" => "g.in")
    return connect!(m, "g.out" => "x.in")
end
final(m) = simulate(m; stop = 1)["x.out"][end]

m = loop()
s = start_editor(m; workspace)
try
    start = call(s, "start")
    doc, number = start["document"], start["drawing"]

    @testset "from the window to the workspace" begin
        @test start["in_workspace"] && start["path"] === nothing && !start["unsaved"]
        @test [b["name"] for b in doc["blocks"]] == ["u", "g", "x"]
        # Nothing was changed, so the blocks stay the very same.
        blocks = m.blocks
        doc["layout"] = Dict("g" => Dict("x" => 300, "y" => 40))
        r = check(s, doc, number)
        @test r["drawing"] > number && !r["behind"] && m.blocks === blocks
        number = r["drawing"]
        @test check(s, doc, number)["drawing"] == number && changes(s, number) == Dict()

        setting(doc, "g")["k"] = 5
        doc["name"] = "renamed"
        number = check(s, doc, number)["drawing"]
        @test m.name == "renamed" && m.blocks[2].k == 5 && final(m) ≈ 5

        # With a mistake, the model waits.
        setting(doc, "g")["k"] = Dict("param" => "nothing_here")
        r = check(s, doc, number)
        @test r["behind"] && r["drawing"] == number && length(r["problems"]) == 1
        @test final(m) ≈ 5
        setting(doc, "g")["k"] = Dict("param" => "Kp")
        r = check(s, doc, number)
        @test !r["behind"] && final(m) ≈ 6
        number = r["drawing"]
        # A new value of the variable counts from the next check.
        Core.eval(workspace, :(Kp = 7))
        number = check(s, doc, number)["drawing"]
        @test final(m) ≈ 7
    end

    @testset "from the workspace to the window" begin
        add!(m, "h", Gain(3))
        connect!(m, "x.out" => "h.in")
        r = changes(s, number)
        doc = r["document"]
        @test r["drawing"] > number && length(doc["blocks"]) == 4 &&
              length(doc["connections"]) == 3
        # Positions and expressions stay.
        @test doc["layout"]["g"] == Dict("x" => 300, "y" => 40)
        @test setting(doc, "g")["k"] == Dict("param" => "Kp")

        # A change from the page that had not seen this gets it first, and does not undo it.
        old = deepcopy(doc)
        pop!(old["blocks"])
        pop!(old["connections"])
        @test length(check(s, old, number)["document"]["blocks"]) == 4 &&
              length(m.blocks) == 4
        number = r["drawing"]

        # A setting changed in Julia takes the place of an expression.
        m.blocks[2] = Gain(9)
        r = changes(s, number)
        @test setting(r["document"], "g")["k"] == 9
        doc, number = r["document"], r["drawing"]
    end

    @testset "two windows" begin
        other = start_editor(m; workspace)
        try
            @test call(other, "start")["drawing"] == number
            setting(doc, "h")["k"] = 4
            r = check(other, doc, number)
            @test setting(changes(s, number)["document"], "h")["k"] == 4
            number = r["drawing"]
        finally
            close(other)
        end
        @test isopen(s)
    end

    @testset "blocks that cannot be shown" begin
        @test_throws "not registered" start_editor(add!(Model("odd"), "o", Odd()))
        add!(m, "o", Odd())
        r = check(s, doc, number)
        @test occursin("cannot be shown", r["trouble"]) && length(m.blocks) == 5
    end
finally
    close(s)
end

@testset "files" begin
    folder = mktempdir()
    path = joinpath(folder, "loop.toml")
    m = loop()
    s = start_editor(m)
    try
        start = call(s, "start")
        doc = start["document"]
        doc["layout"] = Dict("g" => Dict("x" => 300, "y" => 40))
        doc["variables"] = Dict("K" => 5)
        doc["simulation"] = Dict("stop" => 3)
        setting(doc, "g")["k"] = Dict("param" => "K")
        check(s, doc, start["drawing"])
    finally
        close(s)
    end
    # What the window knew is still there without it, and in a file.
    save_model(path, m)
    text = read(path, String)
    @test occursin("k = { param = \"K\" }", text) && occursin("x = 300", text) &&
          occursin("stop = 3", text)
    again = load_model(path)
    @test final(again) ≈ 5
    save_model(joinpath(folder, "copy.toml"), again)
    @test read(joinpath(folder, "copy.toml"), String) == text
    # A value given on loading is the one that is kept.
    @test load_model(path; K = 8).drawing.document["variables"]["K"] == 8

    # A model from a file is saved to that file.
    loaded = load_model(path)
    s = start_editor(loaded)
    try
        start = call(s, "start")
        @test start["path"] == path && !start["unsaved"] &&
              start["document"]["layout"]["g"]["x"] == 300
        loaded.blocks[1] = Constant(2)
        r = changes(s, start["drawing"])
        @test call(s, "save", Dict("document" => r["document"]))["path"] == path
        @test final(load_model(path)) ≈ 10
        @test changes(s, r["drawing"]) == Dict()        # saving is not a change
    finally
        close(s)
    end
    # Opened again, it knows that the file is up to date, and a copy does not own the file.
    for (model, owner) in ((loaded, path), (copy(loaded), nothing))
        s = start_editor(model)
        start = call(s, "start")
        @test start["path"] == owner && !start["unsaved"] &&
              start["document"]["layout"]["g"]["x"] == 300
        close(s)
    end

    # A file used by the model is found from wherever the model is saved.
    outer = Model("outer")
    add!(outer, "part", ModelReference(path; variables = (; K = 2)))
    mkdir(joinpath(folder, "sub"))
    for place in (joinpath(folder, "outer.toml"), joinpath(folder, "sub", "outer.toml"))
        save_model(place, outer)
        @test load_model(place).blocks[1].model.blocks[2].k == 2
        s = start_editor(outer)
        start = call(s, "start")
        r = check(s, start["document"], start["drawing"])
        @test isempty(r["problems"]) && !r["behind"]
        close(s)
    end
end

end
