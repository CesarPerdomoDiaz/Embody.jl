# Bode: the frequency response of a loop, and its gain and phase margins.
#
# A PI controller, an elevator actuator, and the pitch rate response of an aircraft, in series.
# Between "error" and "pitch_rate" this is the open loop.

using SimulationLink

m = Model("pitch_rate_loop")
add!(m, "error", Inport())
add!(m, "controller", PID(1.2, 3))
add!(m, "actuator", TransferFunction([20], [1, 20]))
add!(m, "aircraft", TransferFunction([4, 6], [1, 3, 9]))
add!(m, "pitch_rate", Outport())
connect!(m, "error.out" => "controller.in")
connect!(m, "controller.out" => "actuator.in")
connect!(m, "actuator.out" => "aircraft.in")
connect!(m, "aircraft.out" => "pitch_rate.in")

r = frequency_response(linearise(m))                    # it chooses the frequencies by itself
w, magnitude, phase = r.frequency, r.magnitude[:, 1, 1], r.phase[:, 1, 1]

# Where a falling curve crosses a level, on a straight line between the points.
function crossing(values, level, other)
    k = findfirst(i -> values[i] >= level > values[i + 1], 1:(length(values) - 1))
    k === nothing && return (NaN, NaN)
    share = (values[k] - level) / (values[k] - values[k + 1])
    return w[k] + share * (w[k + 1] - w[k]), other[k] + share * (other[k + 1] - other[k])
end
gain_crossover, phase_there = crossing(magnitude, 0, phase)
phase_margin = 180 + phase_there
phase_crossover, magnitude_there = crossing(phase, -180, magnitude)
gain_margin = -magnitude_there

println("Frequency (rad/s)   Magnitude (dB)   Phase (degrees)")
println("─────────────────   ──────────────   ───────────────")
for k in round.(Int, range(1, length(w); length = 9))
    println(
        lpad(round(w[k]; sigdigits = 3), 17), lpad(round(magnitude[k]; digits = 1), 17),
        lpad(round(phase[k]; digits = 1), 18))
end
println("\nPhase margin:   ", round(phase_margin; digits = 1),
    " degrees at ", round(gain_crossover; digits = 2), " rad/s")
println("Gain margin:    ",
    isnan(gain_margin) ? "without limit: the phase never reaches -180 degrees" :
    "$(round(gain_margin; digits = 1)) dB")

# To see the curves:
# - in the editor, press Trim / linearise, linearise, and choose the Bode plot
# - or with the package Plots, which must be installed separately:
#     using Plots
#     plot(plot(w, magnitude; ylabel = "dB"), plot(w, phase; ylabel = "degrees"); layout = (2, 1), xscale = :log10, legend = false)
