# Blocks that exchange data with other simulators while a model runs. How such blocks work is in the design note
# docs/design/004-live.md of Embody.

function check_port(port)
    1 <= port <= 65535 ? Int(port) :
    throw(ArgumentError("a port is a number from 1 to 65535, got $port"))
end

# ---- FlightGear ----

const FLIGHTGEAR_FDM = 24           # versions of its packets, from net_fdm.hxx and net_ctrls.hxx
const FLIGHTGEAR_CONTROLS = 27

"""
    FlightGear(latitude = 37.6189, longitude = -122.375; address = "127.0.0.1", port = 5500, period = 0.02)

Shows the aircraft in FlightGear, a free flight simulator, which then only draws. `north` and `east` are in metres from the
given point, in degrees; `altitude` is in metres above sea level; and `attitude` holds the bank, pitch and
heading angles in radians. The point is San Francisco airport unless you choose another.

Start FlightGear like this, before or after the run:

    fgfs --fdm=null --native-fdm=socket,in,30,,5500,udp --timeofday=noon --lat=37.6189 --lon=-122.375

The Earth is treated as flat, which is good for some tens of kilometres. The package Geodesy finds the position.

Ports: inputs `north`, `east`, `altitude` and `attitude`, a 3-vector.
"""
struct FlightGear <: LinkBlock
    latitude::Float64
    longitude::Float64
    address::String
    port::Int
    rate::Periodic

    function FlightGear(latitude::Real = 37.6189, longitude::Real = -122.375;
            address::AbstractString = "127.0.0.1", port::Integer = 5500, period::Real = 0.02)
        -89 <= latitude <= 89 && -180 <= longitude <= 180 || throw(ArgumentError(
            "the latitude must be from -89 to 89 degrees and the longitude from -180 to 180; got $latitude and $longitude"))
        return new(latitude, longitude, address, check_port(port), Periodic(period))
    end
end
function inports(::FlightGear)
    (Port(:north; unit = "m"), Port(:east; unit = "m"), Port(:altitude; unit = "m"),
        Port(:attitude; size = (3,), unit = "rad"))
end
open_link(block::FlightGear, live) = (UDPSocket(), find_address(block.address))
close_link(::FlightGear, (socket, _)) = close(socket)
function send!(block::FlightGear, (socket, place), u, t)
    send_packet(socket, place, block.port, flightgear_packet(
        block, u[1][], u[2][], u[3][], u[4]))
end

function flightgear_packet(block::FlightGear, north_m, east_m, altitude_m,
        (bank_rad, pitch_rad, heading_rad))
    start = Geodesy.LLA(block.latitude, block.longitude, 0.0)
    here = Geodesy.LLA(Geodesy.ENU(east_m, north_m, 0.0), start, Geodesy.wgs84)
    io = IOBuffer()
    put(values...) = foreach(value -> write(io, hton(value)), values)
    put(UInt32(FLIGHTGEAR_FDM), UInt32(0), deg2rad(here.lon),
        deg2rad(here.lat), Float64(altitude_m))
    put(Float32(altitude_m), Float32(bank_rad), Float32(pitch_rad), Float32(heading_rad))
    write(io, zeros(UInt8, 408 - position(io)))     # speeds, engines, wheels and more, which it does not need
    return take!(io)
end

"""
    FlightGearControls(port = 5501; period = 0.02)

Receives the controls that a pilot moves in FlightGear, with its own keys, mouse or joystick. So you can fly your
model from the window of FlightGear. Add this to its command line, next to that of [`FlightGear`](@ref):

    --native-ctrls=socket,out,30,127.0.0.1,5501,udp

`aileron`, `elevator` and `rudder` go from -1 to 1, `throttle` and `flaps` from 0 to 1. All are 0 until data arrives.
In FlightGear, a positive aileron rolls right and a negative elevator raises the nose.

Ports: outputs `aileron`, `elevator`, `rudder`, `throttle` and `flaps`.
"""
struct FlightGearControls <: LinkBlock
    port::Int
    rate::Periodic
    function FlightGearControls(port::Integer = 5501; period::Real = 0.02)
        new(check_port(port), Periodic(period))
    end
end
function outports(::FlightGearControls)
    map(Port, (:aileron, :elevator, :rudder, :throttle, :flaps))
end
initial_discrete(::FlightGearControls) = zeros(5)
outputs!(y, ::FlightGearControls, x, z, u, t) = (foreach(k -> y[k][] = z[k], 1:5); nothing)
open_link(block::FlightGearControls, live) = listen_on("127.0.0.1", block.port)
close_link(::FlightGearControls, link) = close_udp(link)
function receive!(z, ::FlightGearControls, link, t)
    packet, _, count = latest(link)
    count > 0 && read_flightgear_controls!(z, packet)
    return nothing
end
function read_flightgear_controls!(z, packet)
    number(T, start) = ntoh(only(reinterpret(T, packet[(start + 1):(start + sizeof(T))])))
    length(packet) >= 168 && number(UInt32, 0) == FLIGHTGEAR_CONTROLS ||
        throw(ArgumentError(
            "the data from FlightGear is not in the form this block knows; check the option `--native-ctrls`"))
    for (k, start) in enumerate((8, 16, 24, 160, 56))
        z[k] = number(Float64, start)
    end
    return nothing
end

# ---- ArduPilot ----

"""
    ArduPilot(period = 0.0025; port = 9002, channels = 8, output = "pwm", wait = 60)

Lets the autopilot ArduPilot fly your model, with its software-in-the-loop simulator (SITL). Your model is the aircraft: it
sends motion and position, and receives what ArduPilot sends to the servos and motors. Start ArduPilot with

    sim_vehicle.py -v ArduPlane --model JSON:127.0.0.1 --console --map

where the address is that of the computer that runs your model. The block accepts connections from other computers too, unless
`address` is `"127.0.0.1"`. At each sample the model waits for ArduPilot, so both stay in
step. The run begins when ArduPilot connects, and stops with an error if nothing is heard for `wait` seconds. The period must
not exceed that of ArduPilot's own loop: 0.0025 s for a copter, 0.02 s for a plane.

- `rates`: the turn rates p, q and r, in rad/s.
- `acceleration`: what an accelerometer in the body axes forward, right and down measures, in m/s². This is without
  gravity, so it is `[0, 0, -9.81]` at rest.
- `attitude`: bank, pitch and heading, in radians.
- `velocity` and `position`: north, east and down, in m/s, and in metres from home.

`output` is `"pwm"`, for pulses of 1000 to 2000 µs, or `"scaled"`, for -1 to 1.

Ports: these five inputs, all 3-vectors, and output `servos`, a vector with one element for each of the `channels`.
"""
struct ArduPilot <: LinkBlock
    rate::Periodic
    port::Int
    channels::Int
    scaled::Bool
    wait::Float64
    address::String

    function ArduPilot(period::Real = 0.0025; port::Integer = 9002, channels::Integer = 8,
            output::AbstractString = "pwm", wait::Real = 60, address::AbstractString = "0.0.0.0")
        1 <= channels <= 32 || throw(ArgumentError("use 1 to 32 channels, got $channels"))
        output in SERVO_OUTPUTS ||
            throw(ArgumentError("unknown output `$output`; use `pwm` or `scaled`"))
        isfinite(wait) && wait > 0 ||
            throw(ArgumentError("the time to wait must be positive, got $wait"))
        return new(
            Periodic(period), check_port(port), channels, output == "scaled", wait, address)
    end
end
const SERVO_OUTPUTS = ["pwm", "scaled"]
const SERVO_PACKETS = Dict{UInt16, Int}(18458 => 16, 29569 => 32)      # first number => channels

function inports(::ArduPilot)
    map(name -> Port(name; size = (3,)), (
        :rates, :acceleration, :attitude, :velocity, :position))
end
outports(block::ArduPilot) = (Port(:servos; size = block.channels == 1 ? () : (block.channels,)),)
# Before ArduPilot sends anything: the servos in the middle.
initial_discrete(block::ArduPilot) = fill(block.scaled ? 0.0 : 1500.0, block.channels)
outputs!(y, ::ArduPilot, x, z, u, t) = (copyto!(y[1], z); nothing)

mutable struct ArduPilotLink
    const udp::Any
    const live::Any
    const timer::Timer              # wakes a waiting run now and then, to see whether it should stop
    seen::Int                       # packets
    frame::Int                      # the number that ArduPilot gave to the last one used
    reply::Vector{UInt8}
end
function open_link(block::ArduPilot, live)
    udp = listen_on(block.address, block.port)
    timer = Timer(_ -> notify(udp.news), 0.1; interval = 0.1)
    return ArduPilotLink(udp, live, timer, 0, -1, UInt8[])
end
close_link(::ArduPilot, link) = (close(link.timer); close_udp(link.udp))

function receive!(z, block::ArduPilot, link, t)
    began_s = time_ns() / 1e9
    while !(@atomic link.live.stopping)
        packet, sender, count = latest(link.udp)
        if count > link.seen
            link.seen = count
            servos = read_servos(packet)
            if servos !== nothing && servos[1] == link.frame && !isempty(link.reply)
                # It repeats a frame when our answer was lost. The model must not go on without it.
                send_back(link.udp, sender, link.reply)
            elseif servos !== nothing
                link.frame, pulses = servos
                for k in 1:min(block.channels, length(pulses))
                    z[k] = block.scaled ? (pulses[k] - 1500) / 500 : pulses[k]
                end
                return nothing
            end
        end
        time_ns() / 1e9 - began_s > block.wait && throw(ArgumentError(
            link.frame < 0 ?
            "ArduPilot has not connected to UDP port $(block.port) within $(block.wait) s" :
            "nothing was heard from ArduPilot for $(block.wait) s"))
        wait(link.udp.news)
    end
    return nothing
end

function read_servos(packet)
    length(packet) >= 8 || return nothing
    channels = get(SERVO_PACKETS, ltoh(only(reinterpret(UInt16, packet[1:2]))), 0)
    channels > 0 && length(packet) >= 8 + 2channels || return nothing
    return Int(ltoh(only(reinterpret(UInt32, packet[5:8])))),
    Int.(ltoh.(reinterpret(UInt16, packet[9:(8 + 2channels)])))
end

function send!(block::ArduPilot, link, u, t)
    _, sender, _ = latest(link.udp)
    sender === nothing && return nothing
    list(value) = collect(Float64, value)
    text = JSON.json((;
        timestamp = t, imu = (; gyro = list(u[1]), accel_body = list(u[2])),
        position = list(u[5]), attitude = list(u[3]), velocity = list(u[4])))
    link.reply = Vector{UInt8}("\n" * text * "\n")
    return send_back(link.udp, sender, link.reply)
end
