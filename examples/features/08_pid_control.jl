# A PID controller with a limited output, which does not wind up.
#
# A heater can give only 0 to 100 W, so a large step in the target keeps it at the limit for a while.

using SimulationLink

function heater(; anti_windup)
    m = Model("heater")
    add!(m, "target", Step(; time = 0, after = 60))
    add!(m, "error", Sum("+-"))
    # The PID knows its own limits. Without that, its integral keeps growing while the heater is at its limit.
    add!(m, "pid", anti_windup ? PID(4, 0.8, 0; lower = 0, upper = 100) : PID(4, 0.8, 0))
    add!(m, "limit", Saturation(0, 100))
    add!(m, "oven", TransferFunction([1], [20, 1]))
    add!(m, "temperature", Outport())
    connect!(m, "target.out" => "error.in1")
    connect!(m, "oven.out" => "error.in2")
    connect!(m, "error.out" => "pid.in")
    connect!(m, "pid.out" => "limit.in")
    connect!(m, "limit.out" => "oven.in")
    return connect!(m, "oven.out" => "temperature.in")
end

good, bad = simulate(heater(; anti_windup = true); stop = 120),
simulate(heater(; anti_windup = false); stop = 120)
println("Highest temperature (target: 60)\n")
println("  PID that knows its limits: ", round(maximum(good["temperature"]); digits = 1))
println("  PID that does not:         ", round(maximum(bad["temperature"]); digits = 1))

isinteractive() && plot_signals(["knows its limits" => good, "does not" => bad],
    "temperature", "limit.out"; layout = "separate")
