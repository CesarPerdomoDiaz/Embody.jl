# Linearise: a linear model x' = A x + B u, y = C x + D u, close to an operating point.
#
# The pendulum here is not linear: angle'' = -(g / l) sin(angle) - 0.5 angle' + torque

using SimulationLink

m = Model("pendulum")
add!(m, "torque", Inport())
add!(m, "acceleration", Formula("-9.81 * sin(a) - 0.5 * w + u"; inputs = "a, w, u"))
add!(m, "rate", Integrator())
add!(m, "angle", Integrator())
add!(m, "y", Outport())
connect!(m, "angle.out" => "acceleration.a")
connect!(m, "rate.out" => "acceleration.w")
connect!(m, "torque.out" => "acceleration.u")
connect!(m, "acceleration.out" => "rate.in")
connect!(m, "rate.out" => "angle.in")
connect!(m, "angle.out" => "y.in")

function at_angle(angle)
    spec = operspec(m)
    spec.outputs["y"].y = angle
    spec.outputs["y"].known = true
    return linearise(m, findop(m, spec))                # from every Inport to every Outport
end

down, up = at_angle(0), at_angle(pi)
display(down)
println("\n\nHanging down it is stable, with poles ", round.(down.poles; digits = 3))
println("Standing up it is not:             ", round.(up.poles; digits = 3))

# Choose other points with linear analysis points, here from the torque to the rate:
to_rate = linearise(m, [linio("torque", "input"), linio("rate", "output")])
println("From torque to rate: C = ", to_rate.C)
