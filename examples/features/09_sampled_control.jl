# A digital controller with two sample times, controlling a continuous motor.
#
# The controller runs every 10 ms. Its target passes a filter that runs every 50 ms.

using SimulationLink

m = Model("digital")
add!(m, "target", Step(; time = 0.2, after = 100))
add!(m, "smooth", LowPassFilter(15, 0.05))              # cut-off in rad/s, period in seconds
add!(m, "sensor", ZeroOrderHold(0.01))                  # reads the speed every 10 ms
add!(m, "error", Sum("+-"))
add!(m, "pid", PID(0.4, 4, 0; period = 0.01, lower = -24, upper = 24))
add!(m, "motor", TransferFunction([10], [0.1, 1]))
add!(m, "speed", Outport())
connect!(m, "target.out" => "smooth.in")
connect!(m, "smooth.out" => "error.in1")
connect!(m, "motor.out" => "sensor.in")
connect!(m, "sensor.out" => "error.in2")
connect!(m, "error.out" => "pid.in")
connect!(m, "pid.out" => "motor.in")
connect!(m, "motor.out" => "speed.in")

out = simulate(m; stop = 2)
changes(name) = count(!iszero, diff(out[name]))
println("Final speed:                ", round(out["speed"][end]; digits = 2), "   (target: 100)")
println("Changes of the PID output:  ", changes("pid.out"), " in 2 s")
println("Changes of the filter:      ", changes("smooth.out"), " in 2 s")

isinteractive() && plot_signals(out, "speed", "smooth.out", "pid.out"; layout = "separate")
