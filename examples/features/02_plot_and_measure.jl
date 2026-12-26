# Name signals, plot them, measure them, and compare two runs.

using SimulationLink

function spring(damping)
    m = Model("spring")
    add!(m, "force", Step(; time = 1, after = 4))
    add!(m, "mass", TransferFunction([1], [1, damping, 4]))
    add!(m, "view", Scope())
    connect!(m, "force.out" => "mass.in")
    connect!(m, "mass.out" => "view.in")
    return name_signal!(m, "mass.out", "position")
end

light, heavy = simulate(spring(0.4); stop = 20), simulate(spring(1.6); stop = 20)

info = step_info(light, "position"; from = 1)           # one value is info.overshoot
display(info)
println()

display(signal_statistics(light, "position"; from = 1))
println()

f = spectrum(light, "position"; from = 1)
strongest = f.frequency[argmax(f.amplitude[2:end]) + 1]
println("Swings at:           ", round(strongest; digits = 2), " Hz   (natural frequency: 2 rad/s = 0.32 Hz)")

d = compare_results(light, heavy, "position")
println("Effect of damping:   ", round(d.largest; digits = 2),
    " at most, at ", round(d.at; digits = 1), " s")
println("Position at 2.5 s:   ", round(signal_at(light, "position", 2.5); digits = 3))

even = resample_signals(light, 0.1)                     # evenly spaced, for other tools
println("Evenly spaced:       ", length(even.time),
    " points, from ", length(light.time), " solver steps")

isinteractive() &&
    plot_signals(["light damping" => light, "more damping" => heavy], "position")
