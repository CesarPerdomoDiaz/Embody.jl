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

info = step_info(light, "position"; from = 1)
println("Overshoot ", round(info.overshoot; digits = 1),
    " %, settles in ", round(info.settling_time; digits = 1), " s")

s = signal_statistics(light, "position"; from = 1)
println("Between ", round(s.minimum; digits = 3), " and ",
    round(s.maximum; digits = 3), ", mean ", round(s.mean; digits = 3))

f = spectrum(light, "position"; from = 1)
strongest = f.frequency[argmax(f.amplitude[2:end]) + 1]
println("It swings at about ", round(strongest; digits = 2), " Hz (natural frequency 2 rad/s = 0.32 Hz)")

d = compare_results(light, heavy, "position")
println("More damping changes the position by up to ",
    round(d.largest; digits = 2), ", at ", round(d.at; digits = 1), " s")

println("Position at 2.5 s: ", round(signal_at(light, "position", 2.5); digits = 3))
even = resample_signals(light, 0.1)                     # evenly spaced, for other tools
println(length(light.time), " solver steps became ", length(even.time), " even ones")

isinteractive() &&
    plot_signals(["light damping" => light, "more damping" => heavy], "position")
