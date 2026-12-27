module LiveTests

using SimulationLink, Test
using SimulationLink: LiveRun, set_keys!, recent_result, start_editor, trim_document,
                      read_document
import HTTP, JSON

@testset "in step with the clock" begin
    m = Model("t")
    add!(m, "x", Sine())
    simulate(m; stop = 0.1, pace = 10)
    # Not much more than asked, even on a busy computer, and never less.
    @test 0.99 < (@elapsed simulate(m; stop = 1, pace = 1)) < 2
    @test 0.49 < (@elapsed simulate(m; stop = 1, pace = 2, step = 0.01)) < 1.5
    @test_throws ArgumentError simulate(m; stop = 1, pace = -1)

    live = LiveRun(1.0)
    @atomic live.paused = true
    run = @async simulate(m; stop = 0.5, live)
    sleep(0.8)
    @test !istaskdone(run)
    @atomic live.paused = false
    @test timedwait(() -> istaskdone(run), 10) == :ok
    @test fetch(run).time[end] == 0.5

    live = LiveRun(1.0)
    run = @async simulate(m; stop = 100, live)
    @test timedwait(() -> recent_result(live, 0.3) !== nothing, 10) == :ok
    sleep(0.6)
    recent = recent_result(live, 0.3)
    @test 0 < recent.time[end] - recent.time[1] <= 0.3
    @atomic live.stopping = true
    @test timedwait(() -> istaskdone(run), 10) == :ok
    @test 0.5 < fetch(run).time[end] < 10
end

@testset "keyboard" begin
    foreach(check_block, (Keyboard(), Joystick(), Joystick(0.1; axes = 1, buttons = 1)))
    m = Model("t")
    add!(m, "stick", Keyboard("ArrowUp", "ArrowDown"; rate = 2))
    add!(m, "throttle", Keyboard(
        "w", "s"; rate = 1, centre = false, x0 = 0.5, lower = 0, upper = 0.8))
    live = LiveRun()
    set_keys!(live, ["ArrowUp", "W"])
    steps = Ref(0)
    # Fixed steps of one sample, so what happens when is certain.
    r = simulate(m; stop = 2, step = 0.02, live,
        after_step = () -> (steps[] += 1) == 50 && set_keys!(live, String[]))
    at(name, t) = signal_at(r, name, t)
    @test at("stick", 0.31) ≈ 0.64 atol = 1e-9
    @test at("stick", 0.99) == 1 && r["stick"][end] == 0
    @test at("throttle", 0.99) == 0.8 && r["throttle"][end] == 0.8
    # Nobody holds a key in a usual run.
    @test all(==(0.5), simulate(m; stop = 1)["throttle"])
    @test_throws ArgumentError Keyboard("", "")
end

@testset "without a joystick, nothing moves" begin
    m = Model("t")
    add!(m, "j", Joystick(; number = 16))
    @test all(==(0), simulate(m; stop = 0.1)["j.axes"])
end

@testset "fly the aircraft" begin
    path = joinpath(pkgdir(SimulationLink), "examples", "fly_aircraft.toml")
    @test read_document(path)["simulation"]["pace"] == 1
    level = simulate(path; stop = 5)
    @test level["aircraft.altitude"][end] ≈ 300 atol = 1e-3
    @test level["aircraft.speed"][end] ≈ 53.64 atol = 1e-3
    fly(key) = (live = LiveRun(); set_keys!(live, [key]); simulate(path; stop = 1.5, live))
    @test rad2deg(fly("ArrowRight")["aircraft.bank"][end]) > 5
    @test rad2deg(fly("ArrowLeft")["aircraft.bank"][end]) < -5
    # As in an aircraft, pulling back (the down key) raises the nose.
    @test fly("ArrowDown")["aircraft.pitch"][end] > level["aircraft.pitch"][1] + 0.02
end

@testset "in the editor" begin
    s = start_editor()
    function call(action, body = Dict())
        r = HTTP.post("http://127.0.0.1:$(HTTP.port(s.server))/api/$action",
            ["Content-Type" => "application/json"],
            JSON.json(merge(Dict{String, Any}("token" => s.token), body)); status_exception = false)
        return JSON.parse(String(r.body); dicttype = Dict{String, Any})
    end
    entry(name, type; more...) = Dict{String, Any}(
        "name" => name, "type" => type, (string(k) => v for (k, v) in more)...)
    model = Dict{String, Any}("document" => Dict{String, Any}("name" => "t",
        "simulation" => Dict{String, Any}("stop" => 60, "pace" => 1),
        "blocks" =>
            [entry("k", "Keyboard"), entry("x", "Integrator"), entry("view", "Scope")],
        "connections" => [
            Dict("from" => "k.out", "to" => "x.in"), Dict("from" => "x.out", "to" => "view.in")]))
    try
        @test call("live") == Dict("running" => false)
        run = @async call("simulate", model)
        @test timedwait(
            () -> haskey(call("live", Dict("plots" => true, "keys" =>
                    ["arrowup"])), "to"), 30) == :ok
        r = call("live", Dict("plots" => true))
        @test r["keys"] == ["arrowup", "arrowdown"]
        @test r["scopes"][1]["name"] == "view"
        number = r["runs"][end]["number"]
        sleep(1)
        r = call("live", Dict("plots" => true, "run" => number))
        @test r["to"] > 0.5 && !haskey(r, "runs")
        line = call("signals", Dict("items" =>
            [Dict("run" => number, "signal" => "x.out")]))
        @test line["series"][1]["lines"][1]["values"][end] > 0
        @test call("live", Dict("paused" => true))["paused"]
        sleep(0.2)
        stopped_at = call("live", Dict("plots" => true, "run" => number))["to"]
        sleep(0.4)
        @test call("live", Dict("plots" => true, "run" => number))["to"] == stopped_at
        call("stop")
        @test timedwait(() -> istaskdone(run), 20) == :ok
        r = fetch(run)
        @test r["stopped"] && r["time"] ≈ stopped_at
        @test length(r["runs"]) == 1

        # Go on, and then again after the end.
        model["document"]["simulation"] = Dict{String, Any}("stop" => stopped_at + 1)
        r = call("simulate", merge(model, Dict("go_on" => true)))
        @test r["time"] ≈ stopped_at + 1 && !r["stopped"]
        r = call("simulate", merge(model, Dict("go_on" => true)))
        @test r["time"] ≈ 2 * (stopped_at + 1)
        @test length(r["runs"]) == 1 || r["runs"][end]["number"] > r["runs"][1]["number"]
        # A model with other blocks cannot go on.
        push!(model["document"]["blocks"], entry("c", "Constant"))
        r = call("simulate", merge(model, Dict("go_on" => true)))
        @test occursin("does not fit block `c`", r["problems"][1]["message"])
    finally
        close(s)
    end
end

end
