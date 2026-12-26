# Keep a large diagram readable: subsystems, and Goto and From blocks instead of long wires.

using SimulationLink

# A model with Inport and Outport blocks can be used as one block in another.
controller = Model("controller")
add!(controller, "error", Inport())
add!(controller, "pi", PID(2, 1))
add!(controller, "command", Outport())
connect!(controller, "error.out" => "pi.in")
connect!(controller, "pi.out" => "command.in")

m = Model("loop")
add!(m, "target", Step(; time = 1))
add!(m, "error", Sum("+-"))
add!(m, "controller", controller)                       # ports controller.error and controller.command
add!(m, "plant", TransferFunction([1], [1, 1]))
add!(m, "send", Goto("measured"))                       # the feedback has no wire
add!(m, "receive", From("measured"))
add!(m, "y", Outport())
connect!(m, "target.out" => "error.in1")
connect!(m, "receive.out" => "error.in2")
connect!(m, "error.out" => "controller.error")
connect!(m, "controller.command" => "plant.in")
connect!(m, "plant.out" => "send.in")
connect!(m, "plant.out" => "y.in")

out = simulate(m; stop = 10)
println("Final value ", round(out["y"][end]; digits = 3), " (target 1)")
println("A signal inside the subsystem: controller/pi.out ends at ",
    round(out["controller/pi.out"][end]; digits = 3))
println("Blocks run in the order: ", join(execution_order(m), ", "))
