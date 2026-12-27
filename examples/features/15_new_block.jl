# Write a new type of block in Julia, with states of its own.
#
# A pendulum: its states are the angle and the rate, its input a torque.

using SimulationLink

struct Pendulum <: AbstractBlock
    length::Float64
    damping::Float64
    start::Float64                  # first angle, in radians
end

SimulationLink.inports(::Pendulum) = (Port(:torque),)
SimulationLink.outports(::Pendulum) = (Port(:angle),)
SimulationLink.feedthrough(::Pendulum) = (false,)       # the angle does not depend on the torque at once
SimulationLink.initial_continuous(block::Pendulum) = [block.start, 0.0]
SimulationLink.outputs!(y, ::Pendulum, x, z, u, t) = (y[1][] = x[1]; nothing)
function SimulationLink.derivatives!(dx, block::Pendulum, x, z, u, t)
    dx[1] = x[2]
    dx[2] = -9.81 / block.length * sin(x[1]) - block.damping * x[2] + u[1][]
    return nothing
end

check_block(Pendulum(1, 0, 0.1))                        # finds common mistakes

model = Model("swing")
add!(model, "none", Constant(0))
add!(model, "pendulum", Pendulum(1, 0, 0.1))
add!(model, "angle", Outport())
connect!(model, "none.out" => "pendulum.torque")
connect!(model, "pendulum.angle" => "angle.in")

out = simulate(model; stop = 10, maxstep = 0.02)
angle = out["angle"]
downward = [out.time[k] for k in 2:length(angle) if angle[k - 1] > 0 >= angle[k]]
period = (downward[end] - downward[1]) / (length(downward) - 1)
println("Time of one swing:   ", round(period; digits = 3), " s   (in theory: ",
    round(2pi * sqrt(1 / 9.81); digits = 3), " s)")

# To use it in the editor and in model files too, see the help of register_block!
