module EditorTests

using SimulationLink, Test
import HTTP, JSON
using SimulationLink: start_editor, points_to_plot, example_names

call(s, action, body = Dict(); token = s.token) = begin
    r = HTTP.post("http://127.0.0.1:$(HTTP.port(s.server))/api/$action", ["Content-Type" => "application/json"],
        JSON.json(merge(Dict{String,Any}("token" => token), body)); status_exception = false)
    r.status, JSON.parse(String(r.body); dicttype = Dict{String,Any})
end
page(s, path) = HTTP.get("http://127.0.0.1:$(HTTP.port(s.server))$path"; status_exception = false)

block(name, type; settings...) = Dict{String,Any}("name" => name, "type" => type, (string(k) => v for (k, v) in settings)...)
wire(from, to) = Dict("from" => from, "to" => to)
doc(blocks, wires = []; kw...) = Dict("document" => Dict{String,Any}("name" => "t", "blocks" => blocks,
    "connections" => wires, (string(k) => v for (k, v) in kw)...))

ramp(; kw...) = doc([block("c", "Constant"; value = 2), block("x", "Integrator"), block("view", "Scope")],
    [wire("c.out", "x.in"), wire("x.out", "view.in")]; kw...)

folder = mktempdir()
session = start_editor(joinpath(folder, "model.toml"))
try

@testset "only our own page is served" begin
    @test page(session, "/").status == 200
    @test page(session, "/main.js").status == 200
    for path in ("/../Project.toml", "/..%2FProject.toml", "/src/editor.jl", "/none")
        @test page(session, path).status == 404
    end
    @test call(session, "start"; token = "guess")[1] == 403
    @test page(session, "/api/start").status == 405
    @test call(session, "nonsense")[1] == 404
end

@testset "start" begin
    status, r = call(session, "start")
    @test status == 200 && r["document"] === nothing && endswith(r["path"], "model.toml")
    gain = only(b for b in r["library"] if b["name"] == "Gain")
    @test gain["ports"]["inputs"] == [Dict("name" => "in", "size" => [])]
    @test gain["settings"][1]["label"] == "Gain"
    @test "motor_speed" in r["examples"]
end

@testset "fixed step, trim and linearise" begin
    lag = [block("u", "Inport"), block("e", "Sum"; signs = "+-"), block("x", "Integrator"), block("y", "Outport"), block("view", "Scope")]
    wires = [wire("u.out", "e.in1"), wire("x.out", "e.in2"), wire("e.out", "x.in"), wire("x.out", "y.in"), wire("x.out", "view.in")]
    # One Euler step of 0.5 s at a time, from 2 with nothing coming in, halves x.
    lag[3]["x0"] = 2
    _, r = call(session, "simulate", doc(lag, wires; simulation = Dict("stop" => 1.0, "solver" => "euler", "step" => 0.5)))
    @test r["scopes"][1]["lines"][1]["values"] == [2, 1, 0.5]
    for (setting, message) in (("solver" => "rk5") => "unknown solver", ("step" => 0) => "positive")
        _, r = call(session, "simulate", doc(lag, wires; simulation = Dict("stop" => 1, "solver" => "rk4", setting)))
        @test occursin(message, r["problems"][1]["message"])
    end

    workspace = Module(:AnalysisWorkspace)
    Core.eval(workspace, :(height = 3))
    s = start_editor(; workspace)
    try
        analysis = Dict("free" => [Dict("signal" => "u.out")], "targets" => [Dict("signal" => "x.out", "value" => Dict("param" => "height"))])
        _, r = call(s, "trim", doc(lag, wires; analysis))
        @test r["free"] == [Dict("name" => "u.out", "value" => "3.0")] && r["states"][1]["value"] == "3.0" && isempty(r["not_set"])
        @test Base.invokelatest(getglobal, workspace, :op) isa OperatingPoint
        _, r = call(s, "linearise", doc(lag, wires; analysis))
        @test r["matrices"][1] == Dict("name" => "A", "rows" => [["-1.0"]]) && r["stable"]
        @test r["poles"] == [Dict("value" => "-1.0", "frequency" => "1.0", "damping" => "1.0")]
        @test Base.invokelatest(getglobal, workspace, :lin) isa LinearModel
        _, r = call(s, "simulate", doc(lag, wires; analysis, simulation = Dict("stop" => 1, "from" => "trim")))
        @test all(≈(3), r["scopes"][1]["lines"][1]["values"])

        _, r = call(s, "linearise", doc(lag, wires; analysis))
        curve = only(r["plots"]["curves"])
        @test curve["output"] == r["outputs"][1] && curve["input"] == r["inputs"][1]
        @test length(curve["magnitude"]) == length(curve["phase"]) == length(r["plots"]["frequency"])
        @test length(curve["step"]) == length(r["plots"]["time"])
        _, r = call(s, "linearise", doc(lag, wires; analysis = merge(analysis, Dict("step_time" => 3))))
        @test r["plots"]["time"][end] == 3

        analysis["free"] = []
        _, r = call(s, "trim", doc(lag, wires; analysis))
        @test occursin("no steady point", r["error"])
        _, r = call(s, "linearise", doc(lag, wires; analysis = Dict("at" => "start", "inputs" => ["nothing.out"])))
        @test occursin("no signal named", r["error"])
        _, r = call(s, "linearise", doc([block("c", "Constant")]; analysis = Dict("at" => "start")))
        @test occursin("Inport", r["error"])
        _, r = call(s, "trim", doc([block("g", "Gain")]))
        @test haskey(r, "problems") || haskey(r, "error")
    finally
        close(s)
    end

    # The choices are saved with the model.
    analysis = Dict("free" => [Dict("value" => 0.5, "signal" => "u.out")], "open_loop" => true)
    _, r = call(session, "format", doc(lag, wires; analysis))
    @test occursin("free = [{ signal = \"u.out\", value = 0.5 }]", r["text"])
    _, back = call(session, "parse", Dict("text" => r["text"]))
    @test back["document"]["analysis"] == analysis
end

@testset "check" begin
    _, r = call(session, "check", doc([block("s", "Sum"; signs = "+-+"), block("c", "Constant"; value = [1, 2])],
        [wire("c.out", "s.in1")]))
    @test [p["name"] for p in r["blocks"]["s"]["inputs"]] == ["in1", "in2", "in3"]
    @test r["blocks"]["c"]["outputs"][1]["size"] == [2]
    errors = filter(p -> p["level"] == "error", r["problems"])
    @test only(errors)["connection"] == 1 && occursin("sizes differ", only(errors)["message"])
    # The rejected connection to in1 is reported once, not also as unconnected.
    @test count(p -> p["level"] == "incomplete", r["problems"]) == 2

    _, r = call(session, "check", doc([block("a", "Gain"), block("b", "Gain")], [wire("a.out", "b.in"), wire("b.out", "a.in")]))
    @test only(r["problems"])["blocks"] == ["a", "b"]

    _, r = call(session, "check", doc([block("s", "Saturation"; lower = "-inf", upper = "inf")]))
    @test all(p -> p["level"] == "incomplete", r["problems"])
end

@testset "simulate" begin
    _, r = call(session, "simulate", ramp(simulation = Dict("stop" => 3)))
    s = only(r["scopes"])
    @test s["name"] == "view" && s["time"][end] == 3
    @test s["lines"][1]["values"] ≈ 2 .* s["time"]

    _, r = call(session, "simulate", ramp(simulation = Dict("stop" => -1)))
    @test occursin("stop time", r["problems"][1]["message"])
    _, r = call(session, "simulate", doc([]))
    @test occursin("empty", r["problems"][1]["message"])
    _, r = call(session, "simulate", doc([block("x", "Integrator")]))
    @test r["problems"][1]["blocks"] == ["x"]
end

@testset "a long run can be stopped" begin
    # An oscillator fast enough to need millions of steps.
    slow = doc([block("v", "Integrator"), block("x", "Integrator"; x0 = 1), block("k", "Gain"; k = -1e12)],
        [wire("v.out", "x.in"), wire("x.out", "k.in"), wire("k.out", "v.in")]; simulation = Dict("stop" => 100))
    run = @async call(session, "simulate", slow)
    sleep(1.5)
    @test !istaskdone(run)
    call(session, "stop")
    @test timedwait(() -> istaskdone(run), 20) == :ok
    @test fetch(run)[2] == Dict("stopped" => true)
end

@testset "subsystems" begin
    inner(k) = block("s", "Subsystem"; blocks = [block("u", "Inport"), block("k", "Gain"; k), block("see", "Scope"), block("y", "Outport")],
        connections = [wire("u.out", "k.in"), wire("k.out", "y.in"), wire("k.out", "see.in")], layout = Dict("k" => Dict("x" => 1, "y" => 2)))
    whole(k, wires = [wire("c.out", "s.u"), wire("s.y", "view.in")]) = doc([block("c", "Constant"; value = 2), inner(k), block("view", "Scope")], wires)
    _, r = call(session, "check", whole(3))
    @test isempty(r["problems"]) && haskey(r["blocks"], "s/k")
    @test [p["name"] for p in r["blocks"]["s"]["inputs"]] == ["u"]
    _, r = call(session, "simulate", whole(3))
    @test Dict(s["name"] => s["lines"][1]["values"][end] for s in r["scopes"]) == Dict("s/see" => 6, "view" => 6)

    # Problems say which diagram they are in.
    _, r = call(session, "check", whole([1 2]))
    errors = filter(p -> p["level"] == "error", r["problems"])
    @test all(p -> p["at"] == "s/", errors) && errors[1]["connection"] == 1
    _, r = call(session, "check", whole("text"))
    @test only(filter(p -> p["level"] == "error", r["problems"]))["blocks"] == ["s/k"]
    _, r = call(session, "check", whole(3, [wire("s.y", "s.u"), wire("s.y", "view.in")]))
    @test only(filter(p -> p["level"] == "error", r["problems"]))["blocks"] == ["s/k"]
    _, r = call(session, "check", doc([block("u", "Inport"), block("y", "Outport")], [wire("u.out", "y.in")]))
    @test isempty(r["problems"])

    _, r = call(session, "format", whole(3))
    @test occursin("[[blocks.connections]]", r["text"]) && occursin("[blocks.layout.k]", r["text"])
    _, again = call(session, "parse", Dict("text" => r["text"]))
    @test call(session, "format", Dict("document" => again["document"]))[2]["text"] == r["text"]
end

@testset "functions and results in the workspace" begin
    workspace = Module(:Workspace)
    shared = start_editor(nothing; workspace)
    try
        m = doc([block("c", "Constant"; value = 2), block("f", "JuliaFunction"; :function => "mine"), block("w", "ToWorkspace"; variable = "kept")],
            [wire("c.out", "f.u"), wire("f.y", "w.in")])
        _, r = call(shared, "check", m)
        @test occursin("no function `mine`", r["problems"][1]["message"])
        Core.eval(workspace, :(mine(u) = 10u))
        _, r = call(shared, "simulate", m)
        @test r["not_set"] == []
        kept = Base.invokelatest(getglobal, workspace, :kept)
        @test all(==(20), kept.values) && length(kept.time) == length(kept.values)
        # A redefined function is used in the next run, and its mistakes are reported.
        Core.eval(workspace, :(mine(u) = error("my own mistake")))
        _, r = call(shared, "simulate", m)
        @test occursin("my own mistake", JSON.json(r))
    finally
        close(shared)
    end
end

@testset "save, format and parse" begin
    @test call(session, "save", ramp())[1] == 200
    path = joinpath(folder, "model.toml")
    @test load_model(path).names == ["c", "x", "view"]
    write(path, read(path, String) * "\n# edited elsewhere\n")
    @test call(session, "save", ramp())[1] == 409
    @test occursin("edited elsewhere", read(path, String))
    @test call(session, "save", merge(ramp(), Dict("overwrite" => true)))[1] == 200
    @test readdir(folder) == ["model.toml"]

    _, r = call(session, "format", doc([block("s", "Saturation"; lower = "-inf")]))
    @test occursin("lower = -inf", r["text"])
    _, r = call(session, "parse", Dict("text" => r["text"]))
    @test r["document"]["blocks"][1]["lower"] == "-inf"
    status, r = call(session, "parse", Dict("text" => "junk"))
    @test status == 400 && occursin("not a valid", r["error"])
end

@testset "examples run" begin
    for name in example_names()
        _, r = call(session, "example", Dict("name" => name))
        _, r = call(session, "simulate", merge(r, Dict("is_example" => true)))
        @test !isempty(r["scopes"])
        # Every example settles on its target.
        lines = r["scopes"][1]["lines"]
        @test lines[end]["values"][end] ≈ Dict("feedback_loop" => 1, "motor_speed" => 10, "digital_motor_control" => 100, "aircraft_trim_harness" => 60, "autopilot_modes" => 5.154, "six_dof_aircraft" => 53.64)[name] rtol = 0.02
    end
    @test call(session, "example", Dict("name" => "../Project"))[1] == 400
    # Another model can be opened from this one, but not just any file.
    status, r = call(session, "open_file", Dict("file" => "none.toml", "is_example" => true))
    @test status == 400 && occursin("no file `none.toml`", r["error"])
    @test call(session, "open_file", Dict("file" => "autopilot_modes.jl", "is_example" => true))[1] == 400
end

finally
    close(session)
end

@testset "workspace" begin
    workspace = Module(:Workspace)
    set(code) = Core.eval(workspace, Meta.parse(code))
    get_out() = Base.invokelatest(getglobal, workspace, :out)
    s = start_editor(; workspace)
    try
        model = ramp(simulation = Dict("stop" => 2))
        model["document"]["blocks"][1]["value"] = Dict("param" => "level")
        _, r = call(s, "check", model)
        @test r["shares_workspace"] && r["workspace"] == []
        @test occursin("no variable named `level`", r["problems"][1]["message"])

        set("level = 4"); set("A = zeros(3, 4)"); set("f(x) = x")   # defined after the editor started
        _, r = call(s, "check", model)
        @test isempty(r["problems"])
        @test r["workspace"] == [Dict("name" => "A", "value" => "3×4 matrix"), Dict("name" => "level", "value" => "4")]

        _, r = call(s, "simulate", model)
        @test isempty(r["not_set"]) && get_out()["view.in"][end] ≈ 8
        set("level = 1")
        call(s, "simulate", model)
        @test get_out()["view.in"][end] ≈ 2

        call(s, "simulate", doc([]))        # a run that fails leaves the last result
        @test get_out()["view.in"][end] ≈ 2
    finally
        close(s)
    end

    blocked = Module(:Blocked)
    Core.eval(blocked, :(const out = 1))
    @test !SimulationLink.set_variable(blocked, "out", "x")
    @test SimulationLink.set_variable(nothing, "out", "x")
end

@testset "closing" begin
    @test !isopen(session)
    s = start_editor()
    @test call(s, "save", ramp())[1] == 400  # it has no file to write to
    call(s, "bye")
    call(s, "start")                          # a reload keeps it alive
    sleep(5)
    @test isopen(s)
    call(s, "bye")
    @test timedwait(() -> !isopen(s), 10) == :ok
    @test_throws "there is no folder" start_editor(joinpath(folder, "nowhere", "m.toml"))
end

@testset "thinning keeps peaks" begin
    v = zeros(100_000, 2)
    v[54_321, 1], v[777, 2] = 5, -3
    keep = points_to_plot(v)
    @test length(keep) < 5000 && issubset([1, 777, 54_321, 100_000], keep)
    @test points_to_plot(zeros(10, 1)) == 1:10
end

end
