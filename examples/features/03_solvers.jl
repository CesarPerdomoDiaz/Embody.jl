# Choose a solver: variable step, stiff, or fixed step.
#
# A very fast actuator (time constant 0.1 ms) drives a slow aircraft mode (5 s).

using SimulationLink

m = Model("fast_and_slow")
add!(m, "command", Step(; time = 0))
add!(m, "actuator", TransferFunction([1], [1e-4, 1]))
add!(m, "aircraft", TransferFunction([1], [5, 1]))
add!(m, "y", Outport())
connect!(m, "command.out" => "actuator.in")
connect!(m, "actuator.out" => "aircraft.in")
connect!(m, "aircraft.out" => "y.in")

exact = 1 - exp(-10 / 5)                                # nearly: the actuator adds almost nothing

usual = simulate(m; stop = 10)                          # changes its step to meet the tolerances
stiff = simulate(m; stop = 10, method = "stiff")        # for fast and slow parts together
fixed = simulate(m; stop = 10, step = 2e-4, method = "rk4")     # the same work every time, as in a real-time program

println("Solver              Points   Error")
println("─────────────────   ──────   ───────")
for (name, r) in ("variable" => usual, "stiff" => stiff, "fixed step, rk4" => fixed)
    error = round(abs(r["y"][end] - exact); sigdigits = 2)
    println(rpad(name, 17), lpad(length(r.time), 9), "   ", error)
end
println("\nThe stiff solver needs far fewer steps here. In most other models the usual one is faster.")
