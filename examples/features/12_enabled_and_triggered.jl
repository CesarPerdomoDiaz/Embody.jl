# Subsystems that run only some of the time.
#
# - "hold" is enabled: it adds up its input only while the signal `on` is above 0.
# - "snapshot" is triggered: it copies its input once, each time `on` rises above 0.

using SimulationLink

adder = Model("adder")
add!(adder, "u", Inport());
add!(adder, "x", Integrator());
add!(adder, "y", Outport())
connect!(adder, "u.out" => "x.in");
connect!(adder, "x.out" => "y.in")

copier = Model("copier")
add!(copier, "u", Inport());
add!(copier, "y", Outport())
connect!(copier, "u.out" => "y.in")

m = Model("switched")
add!(m, "one", Constant(1))
add!(m, "time", Clock())
add!(m, "on", Sine(; frequency = pi, phase = -pi / 2))  # above 0 from 0.5 to 1.5 s, 2.5 to 3.5 s, ...
add!(m, "hold", adder; runs = "enabled")                # also: states = "reset", outputs = "reset"
add!(m, "snapshot", copier; runs = "rising")            # also: "falling", "either"
add!(m, "total", Outport())
add!(m, "last_start", Outport())
connect!(m, "one.out" => "hold.u")
connect!(m, "on.out" => "hold.enable")
connect!(m, "time.out" => "snapshot.u")
connect!(m, "on.out" => "snapshot.trigger")
connect!(m, "hold.y" => "total.in")
connect!(m, "snapshot.y" => "last_start.in")

out = simulate(m; stop = 4)
println("After 4 s it was on for ", round(out["total"][end]; digits = 3), " s in total")
println("It last switched on at ", round(out["last_start"][end]; digits = 3), " s")

isinteractive() && plot_signals(out, "on.out", "total", "last_start"; layout = "separate")
