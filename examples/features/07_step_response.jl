# Step response of a linear model, and what it says about a design.
#
# A roll angle loop: command -> controller -> aircraft -> back

using SimulationLink

function roll_loop(gain)
    m = Model("roll")
    add!(m, "command", Inport())
    add!(m, "error", Sum("+-"))
    add!(m, "gain", Gain(gain))
    add!(m, "aircraft", TransferFunction([5], [1, 2, 0]))       # 5 / (s (s + 2))
    add!(m, "roll", Outport())
    connect!(m, "command.out" => "error.in1")
    connect!(m, "aircraft.out" => "error.in2")
    connect!(m, "error.out" => "gain.in")
    connect!(m, "gain.out" => "aircraft.in")
    return connect!(m, "aircraft.out" => "roll.in")
end

for gain in (0.2, 0.5, 2.0)
    info = step_info(linearise(roll_loop(gain)))
    println("Gain ", rpad(gain, 4), " rises in ",
        round(info.rise_time; digits = 2), " s, settles in ",
        round(info.settling_time; digits = 2), " s, overshoots ", round(info.overshoot; digits = 1), " %")
end

# The curve itself, as numbers:
s = step_response(linearise(roll_loop(0.5)); stop = 5)
println("Highest point ", round(maximum(s.response); digits = 3), " at ",
    round(s.time[argmax(s.response[:, 1, 1])]; digits = 2), " s")
