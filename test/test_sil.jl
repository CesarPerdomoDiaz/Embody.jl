module SILTests

using SimulationLink, Test
using SimulationLink: CCode, c_code, find_c_compiler, read_coverage, reaches_output,
                      replace_controller, test_code
using Random: Xoshiro

connect_all!(m, connections...) = (foreach(c -> connect!(m, c), connections); m)
message(f) =
    try
        f()
        ""
    catch e
        sprint(showerror, e)
    end
function motor()
    load_model(joinpath(pkgdir(SimulationLink), "examples", "digital_motor_control.toml"))
end

# A controller with blocks between its input `e` and output `u`.
function controller(blocks, connections...)
    m = Model("controller")
    add!(m, "e", Inport())
    foreach(b -> add!(m, b...), blocks)
    add!(m, "u", Outport())
    return connect_all!(m, connections...)
end

# It controls a lag, and must follow a sine.
function loop(inner; plant = TransferFunction([2], [0.3, 1]), sub = "c")
    m = Model("loop")
    add!(m, "target", Sine(; frequency = 3))
    add!(m, "error", Sum("+-"))
    add!(m, sub, inner)
    add!(m, "plant", plant)
    return connect_all!(m, "target.out" => "error.in1", "plant.out" => "error.in2",
        "error.out" => "$sub.e", "$sub.u" => "plant.in")
end

@testset "without a compiler" begin
    m = loop(controller(["g" => Gain(2)], "e.out" => "g.in", "g.out" => "u.in"))
    @test occursin("no sample time", message(() -> sil_test(m, "c"; stop = 1)))
    @test occursin("give a `stop` time", message(() -> sil_test(m, "c")))
    @test occursin("`save` cannot be used", message(() -> sil_test(m, "c"; stop = 1, save = ["plant.out"])))
    @test occursin("`from` cannot be used", message(() -> sil_test(m, "c"; stop = 1, from = nothing)))
    @test occursin("`tolerance` must be", message(() -> sil_test(m, "c"; stop = 1, tolerance = -1)))
    @test occursin("so `period` cannot be 0.02",
        message(() -> sil_test(motor(), "controller"; stop = 1, period = 0.02)))
    @test occursin("is not a subsystem", message(() -> sil_test(m, "plant"; stop = 1)))

    # Only paths without a delay count.
    delayed = controller(["z" => UnitDelay(0.1)], "e.out" => "z.in", "z.out" => "u.in")
    @test reaches_output(delayed) == [false] && reaches_output(m.blocks[3].model) == [true]

    report = split("""
            -:    0:Source:a.c
            -:    1:#include <math.h>
            5:    2:    if (a) {
    branch  0 taken 5 (fallthrough)
    branch  1 taken 0
        #####:    3:        b = 1.0;
           3*:    4:    c = d ? 1.0 : 2.0;
    branch  0 taken 2
    branch  1 taken 1
    call    0 returned 5""", "\n")
    c = read_coverage(report)
    @test (c.lines, c.lines_run, c.branches, c.branches_taken) == (3, 2, 4, 3)
    @test c.missed ==
          [(line = 2, text = "if (a) {", reason = "a decision never went both ways"),
        (line = 3, text = "b = 1.0;", reason = "never ran")]
end

compiler = try
    find_c_compiler()
catch e
    e isa ArgumentError || rethrow()
    nothing
end
if compiler === nothing
    @info "There is no C compiler, so the SIL tests are skipped"
else
    @testset "motor speed control: $options" for options in ((;), (; method = "stiff"), (;
        step = 0.001))
        r = sil_test(motor(), "controller"; stop = 1, options...)
        @test r.passed && r.steps == 101 && r.period == 0.01
        @test all(s -> s.largest < 1e-9, r.signals)
        @test [s.name for s in r.signals] == ["controller.voltage", "controller.error"]
        @test maximum(abs, r.code["controller.voltage"]) > 5            # it did control something
        @test r.code["speed.in"][end, :] ≈ [100, 100] rtol = 0.1
        text = sprint(show, "text/plain", r)
        @test occursin("SIL test passed: the C code ran 101 steps of 0.01 s", text)
        if r.coverage !== nothing
            @test r.coverage.lines == r.coverage.lines_run > 10
            @test occursin("lower", only(r.coverage.missed).text)       # that limit is never reached
            @test occursin("lines, ", text)
        end
    end

    @testset "faults in the C code are found" begin
        m = motor()
        code = c_code(m, "controller")
        function with(change)
            source = replace(code.source, change)
            @assert source != code.source
            return CCode(
                code.name, code.header, source, code.inputs, code.outputs, code.period)
        end
        check(change; options...) = test_code(
            m, "controller", with(change); stop = 1, coverage = false, options...)
        r = check(r"0\.3\b" => "0.3001")
        @test !r.passed && any(s -> s.largest > s.allowed && s.at > 0, r.signals)
        @test r.coverage === nothing
        @test occursin("SIL test FAILED", sprint(show, "text/plain", r)) &&
              occursin("DIFFERS", sprint(show, "text/plain", r))
        @test check(r"0\.3\b" => "0.3001"; tolerance = 0.01).passed
        @test !check("_step(controller_state *s, const controller_input *u, controller_output *y)\n{" => "_step(controller_state *s, const controller_input *u, controller_output *y)\n{\n    static int n; if (++n == 50) s->integral += 0.5;").passed
        # Code that does not compile, or stops.
        @test occursin("could not be compiled",
            message(() -> check("#include <math.h>" => "#include <math.h>\n#error on purpose")))
        @test occursin("on purpose",
            message(() -> check("#include <math.h>" => "#include <math.h>\n#error on purpose")))
        stopping = message(() -> check("controller_output *y)\n{" => "controller_output *y)\n{\n    static int n; extern void exit(int); if (++n == 40) exit(3);"))
        @test occursin("the C code stopped after", stopping)
    end

    @testset "a loop that only a delay in the controller breaks" begin
        delayed = controller(["z" => UnitDelay(0.05; x0 = 0.2), "g" => Gain(0.4)],
            "e.out" => "z.in", "z.out" => "g.in", "g.out" => "u.in")
        r = sil_test(loop(delayed; plant = Gain(1.5)), "c"; stop = 2)
        @test r.passed && r.steps == 41 && maximum(abs, r.code["c.u"]) > 0.1
    end

    @testset "where the controller is" begin
        pid = controller(
            ["pid" => PID(1, 2, 0.1; period = 0.02, lower = -0.5, upper = 0.5)],
            "e.out" => "pid.in", "pid.out" => "u.in")
        # In a subsystem of a subsystem, beside another that has the same name.
        outer = controller(["c" => pid, "extra" => Gain(1)], "e.out" => "c.e",
            "c.u" => "extra.in", "extra.out" => "u.in")
        m = loop(outer)
        before = keys(simulate(m; stop = 0.1))
        r = sil_test(m, "c/c"; stop = 2)
        @test r.passed && r.signals[1].name == "c/c.u"
        @test keys(simulate(m; stop = 0.1)) == before                   # the model is as it was
        @test sil_test(m, "c"; stop = 2).passed
        # In a file of its own.
        mktempdir() do folder
            save_model(joinpath(folder, "pid.toml"), pid)
            @test sil_test(loop(ModelReference(joinpath(folder, "pid.toml"))), "c"; stop = 1).passed
        end
        # The whole model, with its inputs from data. One has the name that its block would get.
        whole = Model("whole")
        add!(whole, "controller", Inport(; size = (2,)))
        add!(whole, "g", Gain([1 2; 3 4]))
        add!(whole, "z", UnitDelay(0.1; x0 = [0.0, 1.0]))
        add!(whole, "y", Outport(; size = (2,)))
        connect_all!(whole, "controller.out" => "g.in", "g.out" => "z.in", "z.out" => "y.in")
        r = sil_test(whole; stop = 1, inputs = ["controller" => ([0, 1], [0 1; 2 3.0])])
        @test r.passed && r.code["y"] == r.code["controller_.y"] &&
              r.code["y"][end, :] ≈ [1.8 + 5.6, 5.4 + 11.2]
    end

    @testset "a controller without a sample time" begin
        m = loop(controller(["g" => Gain(2), "s" => Saturation(-1, 1)],
            "e.out" => "g.in", "g.out" => "s.in", "s.out" => "u.in"))
        r = sil_test(m, "c"; stop = 2, period = 0.05)
        @test r.passed && r.steps == 41
    end

    @testset "several rates and switched parts" begin
        part = controller(["i" => DiscreteIntegrator(0.02), "hold" => UnitDelay(0.02)],
            "e.out" => "i.in", "i.out" => "hold.in", "hold.out" => "u.in")
        counter = controller(["z" => UnitDelay(0), "s" => Sum("++")], "e.out" => "s.in1",
            "z.out" => "s.in2", "s.out" => "z.in", "s.out" => "u.in")
        for (states, outputs) in (("held", "reset"), ("reset", "held"))
            inner = Model("inner")
            add!(inner, "e", Inport())
            add!(inner, "slow", LowPassFilter(5, 0.05))
            add!(inner, "p", part; runs = "enabled", states, outputs)
            add!(inner, "n", counter; runs = "either")
            add!(inner, "sum", Sum("+++"))
            add!(inner, "u", Outport())
            connect_all!(inner, "e.out" => "slow.in", "slow.out" => "p.e",
                "e.out" => "p.enable", "e.out" => "n.trigger", "slow.out" => "n.e",
                "p.u" => "sum.in1", "n.u" => "sum.in2", "e.out" => "sum.in3", "sum.out" => "u.in")
            for options in ((;), (; step = 0.002))
                r = sil_test(loop(inner), "c"; stop = 6, options...)
                @test r.passed && r.period == 0.01
                r.coverage === nothing || @test r.coverage.lines_run == r.coverage.lines
            end
        end
    end

    @testset "stopping a test early" begin
        calls = Ref(0)
        @test_throws InterruptException sil_test(
            motor(), "controller"; stop = 1, step = 0.01,
            after_step = () -> (calls[] += 1) == 150 && throw(InterruptException()))
    end
end
end
