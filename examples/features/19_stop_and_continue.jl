# Stop a run, save where it was, and go on later as if it had never stopped.
using SimulationLink

m = Model("tank")
add!(m, "inflow", Noise(0.2, 0.5; mean = 1.0))
add!(m, "net", Sum("+-"))
add!(m, "level", Integrator())
add!(m, "outflow", Gain(0.25))
connect!(m, "inflow.out" => "net.in1")
connect!(m, "outflow.out" => "net.in2")
connect!(m, "net.out" => "level.in")
connect!(m, "level.out" => "outflow.in")

first_part = simulate(m; stop = 10)
file = joinpath(mktempdir(), "tank_at_10s.toml")
save_state(file, first_part)

# Another day:
second_part = simulate(m; from = load_state(file), stop = 30)
joined = vcat(first_part, second_part)
at_once = simulate(m; stop = 30)

println("Level after 30 s, in two parts: ", round(joined["level"][end]; digits = 6))
println("Level after 30 s, in one run:   ", round(at_once["level"][end]; digits = 6))

isinteractive() && plot_signals(joined, "level")
