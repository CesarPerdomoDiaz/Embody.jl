# Blocks that exchange data with the outside while a model runs: a pilot, a network, other simulators.
# What they receive becomes their discrete state at each sample, so that evaluating a model still has no
# side effects, and a run can be stopped and continued. Design: docs/design/004-live.md.

"""
    LinkBlock

A block that exchanges data with the outside while a model runs. It is sampled, and has a field `rate::Periodic`. What it
receives becomes its discrete state, so it needs `initial_discrete`, `outputs!`, and of [`open_link`](@ref), [`receive!`](@ref),
[`send!`](@ref) and [`close_link`](@ref) those that it uses. When a model is trimmed or linearised, its outputs stay as at the start.
"""
abstract type LinkBlock <: AbstractBlock end
sample_time(block::LinkBlock) = block.rate
feedthrough(block::LinkBlock) = map(_ -> false, inports(block))
main_states(::LinkBlock) = 0

# For trimming and linearising: the same ports, with the first outputs all the time.
struct SilentLink{B <: LinkBlock} <: AbstractBlock
    link::B
end
linear_form(block::LinkBlock) = SilentLink(block)
inports(block::SilentLink) = inports(block.link)
outports(block::SilentLink) = outports(block.link)
feedthrough(block::SilentLink) = feedthrough(block.link)
function outputs!(y, block::SilentLink, x, z, u, t)
    outputs!(y, block.link, x, initial_discrete(block.link), u, t)
end
keep_state(::LinkBlock, x, z, y, u) = Float64[], Float64[]
restore_state!(x, z, ::LinkBlock, savedX, savedZ, t) = nothing

# ---- A pilot ----

"""
    Keyboard(increase = "ArrowUp", decrease = "ArrowDown"; rate = 2.0, centre = true, x0 = 0.0,
             lower = -1.0, upper = 1.0, period = 0.02)

A control moved with two keys, in a run in the editor. Its output moves by `rate` per second while a key is held, between
`lower` and `upper`. With `centre`, it goes back to `x0` when no key is held, like a stick; without, it stays, like
a throttle. A key is a letter, a digit, `"Space"`, or a name such as `"ArrowLeft"`, `"PageUp"` or `"Shift"`.

The keys work while the editor's window is the active one. In a run without the editor, the output stays `x0`.

Ports: output `out`.
"""
struct Keyboard <: LinkBlock
    increase::String
    decrease::String
    speed::Float64
    centre::Bool
    x0::Float64
    lower::Float64
    upper::Float64
    rate::Periodic

    function Keyboard(
            increase::AbstractString = "ArrowUp", decrease::AbstractString = "ArrowDown";
            rate::Real = 2.0, centre::Bool = true, x0::Real = 0.0, lower::Real = -1.0,
            upper::Real = 1.0, period::Real = 0.02)
        isempty(strip(increase)) && isempty(strip(decrease)) &&
            throw(ArgumentError("name at least one key"))
        isfinite(rate) && rate > 0 ||
            throw(ArgumentError("the rate must be positive, got $rate"))
        check_limits(x0, lower, upper)
        return new(strip(increase), strip(decrease), rate,
            centre, x0, lower, upper, Periodic(period))
    end
end
outports(::Keyboard) = (Port(:out),)
initial_discrete(block::Keyboard) = [block.x0]
outputs!(y, ::Keyboard, x, z, u, t) = (y[1][] = z[1]; nothing)

open_link(::Keyboard, live) = live
function receive!(z, block::Keyboard, live, t)
    held(key) = !isempty(key) && is_held(live, lowercase(key))
    step = block.speed * Float64(block.rate.period)
    direction = held(block.increase) - held(block.decrease)
    z[1] = direction != 0 ? clamp(z[1] + direction * step, block.lower, block.upper) :
           block.centre ? z[1] + clamp(block.x0 - z[1], -step, step) : z[1]
    return nothing
end

"""
    Joystick(period = 0.02; axes = 4, buttons = 4, number = 1, dead_zone = 0.05)

Reads a joystick, gamepad or RC transmitter with a USB port. `axes` go from -1 to 1. Which one is which, and its
sign, depends on the device: look at them in a [`Scope`](@ref), and use [`Demux`](@ref) and [`Gain`](@ref). `buttons`
are 1 while pressed. Values within `dead_zone` of the centre count as 0. `number` says which device,
if there are several. Without a device, all are 0.

It works whichever window is active, and also in runs without the editor. The package GLFW reads the device.

Ports: outputs `axes` and `buttons`, vectors, or scalars if there is only one.
"""
struct Joystick <: LinkBlock
    rate::Periodic
    axes::Int
    buttons::Int
    number::Int
    dead_zone::Float64

    function Joystick(period::Real = 0.02; axes::Integer = 4, buttons::Integer = 4,
            number::Integer = 1, dead_zone::Real = 0.05)
        1 <= axes <= 16 && 1 <= buttons <= 64 ||
            throw(ArgumentError("use 1 to 16 axes and 1 to 64 buttons; got $axes and $buttons"))
        1 <= number <= 16 ||
            throw(ArgumentError("the number must be from 1 to 16, got $number"))
        0 <= dead_zone < 1 ||
            throw(ArgumentError("the dead zone must be from 0 to below 1, got $dead_zone"))
        return new(Periodic(period), axes, buttons, number, dead_zone)
    end
end
function outports(block::Joystick)
    (Port(:axes; size = port_size(block.axes)),
        Port(:buttons; size = port_size(block.buttons)))
end
initial_discrete(block::Joystick) = zeros(block.axes + block.buttons)
function outputs!(y, block::Joystick, x, z, u, t)
    copyto!(y[1], 1, z, 1, block.axes)
    copyto!(y[2], 1, z, block.axes + 1, block.buttons)
    return nothing
end

open_link(block::Joystick, live) = GLFW.Joystick(block.number - 1)
function receive!(z, block::Joystick, device, t)
    axes, buttons = read_joystick(device)
    for k in 1:block.axes
        value = k <= length(axes) ? clamp(Float64(axes[k]), -1.0, 1.0) : 0.0
        z[k] = abs(value) <= block.dead_zone ? 0.0 :
               sign(value) * (abs(value) - block.dead_zone) / (1 - block.dead_zone)
    end
    for k in 1:block.buttons
        z[block.axes + k] = k <= length(buttons) && buttons[k] != 0
    end
    return nothing
end
function read_joystick(device)
    try
        GLFW.JoystickPresent(device) || return Float64[], Float64[]
        axes, buttons = GLFW.GetJoystickAxes(device), GLFW.GetJoystickButtons(device)
        return something(axes, Float64[]), something(buttons, Float64[])
    catch err         # such as on a computer without a screen
        err isa GLFW.GLFWError || rethrow()
        @warn "The joystick cannot be read" exception=err maxlog=1
        return Float64[], Float64[]
    end
end

# ---- UDP ----

# A socket that keeps the latest packet.
mutable struct UDPLink
    const socket::UDPSocket
    const news::Base.Event
    const lock::ReentrantLock
    const sending::ReentrantLock    # held while something is sent from this socket
    packet::Vector{UInt8}
    sender::Any
    count::Int
end

"""
    listen_on(address, port)

Open a UDP port and keep the latest packet that arrives, for [`latest`](@ref). `address` is `"127.0.0.1"` for programs on this computer
only, or `"0.0.0.0"`. `wait(link.news)` waits for the next packet, or for a `notify(link.news)`. Close it with [`close_udp`](@ref).
"""
function listen_on(address, port)
    socket = UDPSocket()
    place = find_address(address)
    if !(try
        bind(socket, place, port)
    catch
        false
    end)
        close(socket)
        throw(ArgumentError("cannot listen on UDP port $port; another program or run may be using it, or the system keeps it for itself. Try another port"))
    end
    link = UDPLink(socket, Base.Event(true), ReentrantLock(),
        ReentrantLock(), UInt8[], nothing, 0)
    errormonitor(@async while isopen(socket)
        try
            # Julia 1.10 waited for ever if it began to receive in the middle of sending from the same socket.
            # Later versions have not been checked for this, so the lock stays.
            lock(() -> nothing, link.sending)
            sender, packet = recvfrom(socket)
            lock(() -> (link.packet = packet; link.sender = sender; link.count += 1), link.lock)
            notify(link.news)
        catch err
            isopen(socket) || break
            # Windows reports here that nobody listened to what we sent.
            err isa Base.IOError || rethrow()
            sleep(0.01)
        end
    end)
    return link
end
"The latest packet of a link from [`listen_on`](@ref), its sender, and how many have arrived so far."
function latest(link::UDPLink)
    (yield(); lock(() -> (link.packet, link.sender, link.count), link.lock))
end
"Close a link from [`listen_on`](@ref)."
close_udp(link::UDPLink) = close(link.socket)

"Send a packet to a `sender`, as given by [`latest`](@ref), from the port that listens. Other programs expect an answer from there."
function send_back(link::UDPLink, sender, packet)
    lock(() -> send_packet(link.socket, sender.host, sender.port, packet), link.sending)
end

"The place in the network with an address such as `\"127.0.0.1\"` or the name of a computer, for [`send_packet`](@ref)."
function find_address(address)
    try
        return getaddrinfo(address)
    catch err
        err isa InterruptException && rethrow()
        throw(ArgumentError("cannot find a computer with the address `$address`"))
    end
end
"Send a packet from a `UDPSocket`. It is no error if nobody listens."
function send_packet(socket, place, port, packet)
    try
        send(socket, place, port, packet)
    catch err
        err isa Base.IOError || rethrow()     # nobody listens yet, which is no reason to stop
    end
    return nothing
end

function check_port(port)
    1 <= port <= 65535 ? Int(port) :
    throw(ArgumentError("a port is a number from 1 to 65535, got $port"))
end

const PACKETS = ["float64", "float32", "text"]
function check_packet(format)
    format in PACKETS ? Symbol(format) :
    throw(ArgumentError("unknown format `$format`; use one of $(quoted_list(PACKETS))"))
end
function write_packet(format, bigEndian, values::AbstractArray{<:Real})
    format === :text && return Vector{UInt8}(join(values, ",") * "\n")
    T = format === :float64 ? Float64 : Float32
    io = IOBuffer()
    foreach(value -> write(io, bigEndian ? hton(T(value)) : htol(T(value))), values)
    return take!(io)
end
function read_packet!(z, format, bigEndian, packet)
    wrong(what) = throw(ArgumentError("received a UDP packet of $what, but the block expects $(length(z)) numbers as $format"))
    if format === :text
        numbers = map(part -> tryparse(Float64, strip(part)), split(strip(String(copy(packet))), r"[,\s]+"))
        length(numbers) == length(z) && all(!isnothing, numbers) || wrong("other text")
        copyto!(z, numbers)
    else
        T = format === :float64 ? Float64 : Float32
        length(packet) == length(z) * sizeof(T) || wrong("$(length(packet)) bytes")
        numbers = reinterpret(T, packet)
        z .= bigEndian ? ntoh.(numbers) : ltoh.(numbers)
    end
    return nothing
end

"""
    UDPSend(address = "127.0.0.1", port = 5000; period = 0.02, format = "float64", big_endian = false, size = ())

Sends its input to another program, or to another computer or board on the network, every `period` seconds. A packet holds
the elements in order as `"float64"`, `"float32"`, or `"text"` with commas and a new line at the end.

Data is only sent while the model runs. UDP does not check whether anyone receives it.

Ports: input `in`, of the given `size`.
"""
struct UDPSend{N} <: LinkBlock
    address::String
    port::Int
    rate::Periodic
    format::Symbol
    big_endian::Bool
    size::Dims{N}

    function UDPSend(address::AbstractString = "127.0.0.1",
            port::Integer = 5000; period::Real = 0.02,
            format::AbstractString = "float64", big_endian::Bool = false, size::Dims{N} = ()) where {N}
        return new{N}(address, check_port(port), Periodic(period),
            check_packet(format), big_endian, size)
    end
end
inports(block::UDPSend) = (Port(:in; size = block.size),)
open_link(block::UDPSend, live) = (UDPSocket(), find_address(block.address))
close_link(::UDPSend, (socket, _)) = close(socket)
function send!(block::UDPSend, (socket, place), u, t)
    send_packet(socket, place, block.port, write_packet(block.format, block.big_endian, u[1]))
end

"""
    UDPReceive(port = 5001; period = 0.02, format = "float64", big_endian = false, x0 = 0.0, address = "127.0.0.1")

Outputs the latest data that another program has sent to this `port`, looking every `period` seconds, and `x0` until the
first arrives. `x0` also sets the signal size. The formats are those of [`UDPSend`](@ref).

Only programs on this computer can send to it, unless `address` is `"0.0.0.0"`.

Ports: output `out`, the size of `x0`.
"""
struct UDPReceive{V} <: LinkBlock
    port::Int
    rate::Periodic
    format::Symbol
    big_endian::Bool
    x0::V
    address::String

    function UDPReceive(
            port::Integer = 5001; period::Real = 0.02, format::AbstractString = "float64",
            big_endian::Bool = false, x0::Union{Real, AbstractArray{<:Real}} = 0.0,
            address::AbstractString = "127.0.0.1")
        value = parameter(x0)
        return new{typeof(value)}(check_port(port), Periodic(period),
            check_packet(format), big_endian, value, address)
    end
end
outports(block::UDPReceive) = (Port(:out; size = size(block.x0)),)
initial_discrete(block::UDPReceive) = [value for value in vec(collect(block.x0))]
outputs!(y, ::UDPReceive, x, z, u, t) = (copyto!(y[1], z); nothing)
open_link(block::UDPReceive, live) = listen_on(block.address, block.port)
close_link(::UDPReceive, link) = close_udp(link)
function receive!(z, block::UDPReceive, link, t)
    packet, _, count = latest(link)
    count > 0 && read_packet!(z, block.format, block.big_endian, packet)
    return nothing
end
