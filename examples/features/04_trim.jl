# Trim: find the inputs that hold a steady state.
#
# An aircraft in level flight: mass * dV/dt = thrust - drag, with drag = 0.5 rho V^2 S CD.
# Which thrust holds 60 m/s?

using SimulationLink

function aircraft()
    m = Model("aircraft")
    add!(m, "thrust", Inport())
    add!(m, "acceleration", Formula("(T - 0.5 * 1.225 * V^2 * 16 * 0.03) / 1200"; inputs = "T, V"))
    add!(m, "V", Integrator(50))
    add!(m, "speed", Outport())
    connect!(m, "thrust.out" => "acceleration.T")
    connect!(m, "V.out" => "acceleration.V")
    connect!(m, "acceleration.out" => "V.in")
    return connect!(m, "V.out" => "speed.in")
end
m = aircraft()

spec = operspec(m)
spec.outputs["speed"].y = 60
spec.outputs["speed"].known = true                      # this is what we want
spec.inputs["thrust"].min = 0                           # and this may be chosen, from 0 to 3000 N
spec.inputs["thrust"].max = 3000
op = findop(m, spec)
display(op)

by_hand = 0.5 * 1.225 * 60^2 * 16 * 0.03
println("\nThrust found:       ", round(op["thrust"]; digits = 1), " N")
println("Thrust by hand:     ", round(by_hand; digits = 1), " N")

# Start a run there: the speed does not change.
out = simulate(m; stop = 60, from = op)
println("Speed after 60 s:   ", round(out["speed"][end]; digits = 6), " m/s")

# For a whole aircraft, see ../aircraft_trim.jl and ../six_dof_aircraft.jl
