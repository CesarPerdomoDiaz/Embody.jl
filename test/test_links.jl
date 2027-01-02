using Pkg
if dirname(Pkg.project().path) != @__DIR__
    Pkg.activate(@__DIR__)
end

module LinkTests

using Embody, Test, Sockets

connect_all!(model, pairs...) = foreach(pair -> connect!(model, pair), pairs)

# A port that is free now.
function free_port()
    while true
        port, socket = rand(20_000:40_000), UDPSocket()
        found = bind(socket, ip"127.0.0.1", port)
        close(socket)
        found && return port
    end
end

@testset "all follow the rules for blocks" begin
    foreach(check_block,
        (UDPSend(), UDPSend(size = (3,)), UDPReceive(), UDPReceive(x0 = zeros(2))))
    @test_throws ArgumentError UDPSend("127.0.0.1", 0)
    @test_throws ArgumentError UDPReceive(5001; format = "int")
end

function to_itself(port; options...)
    model = Model("t")
    add!(model, "u", Sine(frequency = 0.5))
    add!(model, "c", Constant(5.0))
    add!(model, "both", Mux(2))
    add!(model, "send", UDPSend("127.0.0.1", port; size = (2,), options...))
    add!(model, "receive", UDPReceive(port; x0 = [0.0, -1.0], options...))
    connect_all!(model, "u.out" => "both.in1", "c.out" => "both.in2", "both.out" => "send.in")
    return model
end

@testset "UDP" begin
    for (format, bigEndian) in (("float64", false), ("float32", true), ("text", false))
        result = simulate(to_itself(free_port(); format, big_endian = bigEndian);
            stop = 0.6, pace = 1, step = 0.02)
        @test result["receive"][1, :] == [0, -1]
        @test result["receive"][end, 2] == 5
        # What arrives was sent a sample or so before.
        @test result["receive"][end, 1] in Float64.(Float32.(result["u"])) ||
              result["receive"][end, 1] in result["u"]
        @test result["receive"][end, 1] > 0.2
    end
    # A run lets go of the port, also after an error.
    port = free_port()
    model = Model("t")
    add!(model, "receive", UDPReceive(port; x0 = zeros(3)))
    other = UDPSocket()
    run = @async simulate(model; stop = 20, pace = 1)
    @test timedwait(20; pollint = 0.05) do
        istaskdone(run) || (send(other, ip"127.0.0.1", port, zeros(UInt8, 7)); false)
    end == :ok
    @test_throws "received a UDP packet of 7 bytes" (try
        fetch(run)
    catch err
        throw(err.task.exception)
    end)
    @test simulate(model; stop = 0.1).time[end] == 0.1
    close(other)
    other = UDPSocket()
    @test bind(other, ip"127.0.0.1", port)
    @test_throws "cannot listen on UDP port $port" simulate(model; stop = 0.1)
    close(other)
end

end
