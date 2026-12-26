# Build a model in code, run it, read the results, and save both.
#
# A motor gets a voltage at 1 second and speeds up:   step -> motor -> scope

using SimulationLink

m = Model("motor")
add!(m, "voltage", Step(; time = 1, after = 12))
add!(m, "motor", TransferFunction([2], [0.5, 1]))       # 2 / (0.5 s + 1)
add!(m, "speed", Scope())
connect!(m, "voltage.out" => "motor.in")
connect!(m, "motor.out" => "speed.in")

out = simulate(m; stop = 5)
display(m)
println()
display(out)
println("\nFinal speed: ", round(out["speed"][end]; digits = 2), " rad/s   (expected: 2 x 12 V = 24)")

# Save the model for the editor, and the results for a spreadsheet.
folder = mktempdir()
save_model(joinpath(folder, "motor.toml"), m)
save_csv(joinpath(folder, "motor.csv"), out, ["voltage.out", "motor.out"])

again = simulate(load_model(joinpath(folder, "motor.toml")); stop = 5)
println("Same result from the saved model: ", again["speed"] == out["speed"])
println("Saved in: ", folder)

# At the Julia prompt, `include` of this file also opens a plot. As a diagram: open_editor(m)
isinteractive() && plot_signals(out, "voltage", "speed")
