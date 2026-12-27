# Calculations in the settings of a model file, and a body that falls through the real atmosphere.
using SimulationLink

file = joinpath(mktempdir(), "fall.toml")
write(file, """
format_version = 1
name = "A falling body"

[simulation]
stop = 120

[variables]
mass = 80
area = 0.7
drag = 1.0

[[blocks]]
name = "speed"
type = "Integrator"

[[blocks]]
name = "altitude"
type = "Integrator"
x0 = 12000

[[blocks]]
name = "down"
type = "Gain"
k = -1

[[blocks]]
name = "air"
type = "Atmosphere"

[[blocks]]
name = "gravity"
type = "Gravity"
model = "inverse_square"

[[blocks]]
name = "square"
type = "Product"
operations = "***"

[[blocks]]
name = "drag"
type = "Gain"
k = { expr = "0.5 * drag * area / mass" }

[[blocks]]
name = "net"
type = "Sum"
signs = "+-"
""")
m = load_model(file)
connect!(m, "gravity.g" => "net.in1")
connect!(m, "drag.out" => "net.in2")
connect!(m, "net.out" => "speed.in")
connect!(m, "speed.out" => "down.in")
connect!(m, "down.out" => "altitude.in")
connect!(m, "altitude.out" => "air.altitude")
connect!(m, "altitude.out" => "gravity.altitude")
connect!(m, "air.density" => "square.in1")
connect!(m, "speed.out" => "square.in2")
connect!(m, "speed.out" => "square.in3")
connect!(m, "square.out" => "drag.in")

out = simulate(m; stop = 120)
fastest = maximum(out["speed"])
println("Fastest: ", round(fastest; digits = 1), " m/s, at ",
    round(Int, out["altitude"][argmax(out["speed"])]), " m")
println("After two minutes, in thicker air: ", round(out["speed"][end]; digits = 1), " m/s")

isinteractive() && plot_signals(out, "speed", "altitude")
