module StateTests

using SimulationLink, Test

# One of each kind of memory, with events that do not fall on samples.
function mixed(gain = 1.0)
    m = Model("t")
    add!(m, "u", Sine(amplitude = 2.0, frequency = 1.0))
    parts = ("q" => Quantiser(0.5), "r" => Relay(1, -1),
        "b" => Backlash(1), "d" => TimeDelay(0.3),
        "z" => UnitDelay(0.07), "f" => LowPassFilter(1.0), "x" => Integrator())
    for (name, block) in parts
        add!(m, name, block)
        connect!(m, "u.out" => "$name.in")
    end
    add!(m, "n", Noise(1, 0.01; size = (2,)))
    add!(m, "g", Gain(gain))
    connect!(m, "x.out" => "g.in")
    return m
end
const NAMES = ("q", "r", "b", "d", "z", "f", "x", "n")

@testset "a run in two parts is the same as in one" begin
    m = mixed()
    whole = simulate(m; stop = 10, step = 0.01)
    first_part = simulate(m; stop = 4.12, step = 0.01)
    second = simulate(m; from = first_part, stop = 10, step = 0.01)
    @test second.time[1] == 4.12
    joined = vcat(first_part, second)
    @test joined.time == whole.time && joined.values == whole.values

    # Also when the second part begins between samples, and with a variable step.
    whole = simulate(m; stop = 10)
    joined = simulate(m; stop = 4.123)
    joined = vcat(joined, simulate(m; from = joined, stop = 10))
    for name in NAMES
        @test signal_at(joined, name, 10.0) ≈ signal_at(whole, name, 10.0) atol = 1e-6
    end
end

@testset "the example models" begin
    for name in ("autopilot_modes", "digital_motor_control")
        m = load_model(joinpath(pkgdir(SimulationLink), "examples", "$name.toml"))
        whole = simulate(m; stop = 6, step = 0.001)
        joined = simulate(m; stop = 2.5, step = 0.001)
        joined = vcat(joined, simulate(m; from = joined, stop = 6, step = 0.001))
        @test joined.time == whole.time
        @test isapprox(joined.values, whole.values; nans = true, atol = 1e-9)
    end
end

@testset "in a file" begin
    m = mixed()
    r = simulate(m; stop = 3.03, step = 0.01)
    path = joinpath(mktempdir(), "state.toml")
    save_state(path, r)
    state = load_state(path)
    @test sprint(show, state) == "SimulationState(3.03 s)"
    @test simulate(m; from = state, stop = 5, step = 0.01).values ==
          simulate(m; from = r, stop = 5, step = 0.01).values
    write(path, "name = 1")
    @test_throws "not a saved state" load_state(path)
    write(path, "state_version = 1\ntime = 1.0")
    @test_throws "damaged" load_state(path)
end

@testset "changes between the parts" begin
    r = simulate(mixed(); stop = 2)
    later = simulate(mixed(3.0); from = r, stop = 4)       # another setting
    @test later["g"][end] ≈ 3 * later["x"][end]
    @test later["x"][1] ≈ r["x"][end] atol = 1e-9
    other = mixed()
    add!(other, "more", Constant(1))
    @test_throws "does not fit block `more`" simulate(other; from = r, stop = 4)
    @test_throws "goes on from 2" simulate(mixed(); from = r, start = 1, stop = 4)
    @test_throws ArgumentError simulate(mixed(); from = r, stop = 1)
    @test_throws "must begin at" vcat(r, r)
end

@testset "stopping early" begin
    for options in ((;), (; step = 0.01))
        m, steps = mixed(), Ref(0)
        r = simulate(
            m; stop = 10, after_step = () -> (steps[] += 1) == 50 ? :stop :
                                             nothing, options...)
        @test 0 < r.time[end] < 10
        whole = vcat(r, simulate(m; from = r, stop = 10, options...))
        @test whole["x"][end] ≈ simulate(m; stop = 10, options...)["x"][end] atol = 1e-5
    end
end

end
