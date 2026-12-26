# Write a controller as C code, for a flight computer or another small processor.

using SimulationLink

m = load_model(joinpath(@__DIR__, "..", "digital_motor_control.toml"))
folder = mktempdir()                                    # use a folder of your own project here
files = generate_c(m, "controller"; folder)
println("Written: ", join(basename.(files), " and "), " in ", folder)

println("\nThe step function:")
source = read(joinpath(folder, "controller.c"), String)
println(source[first(findfirst("void controller_step", source)):end])

# Only sampled blocks can be written as C. The message says what to change:
continuous = Model("continuous")
add!(continuous, "u", Inport());
add!(continuous, "x", Integrator());
add!(continuous, "y", Outport())
connect!(continuous, "u.out" => "x.in");
connect!(continuous, "x.out" => "y.in")
reason = try
    generate_c(continuous; folder)
catch e
    e.msg
end
println(reason)
