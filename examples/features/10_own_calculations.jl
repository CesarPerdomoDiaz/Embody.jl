# Your own calculations: a formula, a table of data, and a Julia function.
#
# Lift of a wing: 0.5 rho V^2 S CL, with CL from a table of the angle of attack.

using SimulationLink

# Any Julia code can be used, but it cannot be written as C. A Formula or a table can.
air_density(altitude) = 1.225 * (1 - 2.25577e-5 * altitude)^4.2559

m = Model("lift")
add!(m, "alpha", Clock())                               # sweeps from 0 to 20 degrees in 20 s
add!(m, "altitude", Constant(2000))
add!(m, "CL", Lookup1D([0, 5, 10, 15, 20], [0.2, 0.7, 1.2, 1.5, 1.1]))
add!(m, "density", JuliaFunction(air_density; inputs = "altitude", outputs = "rho"))
add!(m, "lift", Formula("0.5 * rho * 60^2 * 16 * CL"; inputs = "rho, CL"))
add!(m, "L", Outport())
connect!(m, "alpha.out" => "CL.in")
connect!(m, "altitude.out" => "density.altitude")
connect!(m, "density.rho" => "lift.rho")
connect!(m, "CL.out" => "lift.CL")
connect!(m, "lift.out" => "L.in")

out = simulate(m; stop = 20, maxstep = 0.1)             # short steps, to find the highest point well
k = argmax(out["L"])
println("Air density at 2000 m:   ", round(out["density.rho"][1]; digits = 4), " kg/m^3")
println("Most lift:               ", round(out["L"][k] / 1000; digits = 1), " kN at ",
    round(out.time[k]; digits = 1), " degrees, just before the stall")

isinteractive() && plot_signals(out, "L")
