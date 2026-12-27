# Test signals, noise, and the imperfections of real sensors and actuators.

const WAVES = ["sine", "square", "triangle", "sawtooth"]

"""
    SignalGenerator(wave = "square"; amplitude = 1.0, frequency = 1.0, width = 0.5, bias = 0.0)

Outputs a repeating `"sine"`, `"square"`, `"triangle"` or `"sawtooth"` wave of `frequency` cycles per
second, between `bias - amplitude` and `bias + amplitude`. All but the square wave start at `bias` and
rise. `width` is the share of each cycle for which a square wave is high.

Ports: output `out`, a scalar.
"""
struct SignalGenerator <: AbstractBlock
    wave::Symbol
    amplitude::Float64
    frequency::Float64
    width::Float64
    bias::Float64

    function SignalGenerator(wave::AbstractString = "square"; amplitude::Real = 1.0,
            frequency::Real = 1.0, width::Real = 0.5, bias::Real = 0.0)
        wave in WAVES ||
            throw(ArgumentError("unknown wave `$wave`; use one of $(quoted_list(WAVES))"))
        isfinite(frequency) && frequency > 0 ||
            throw(ArgumentError("the frequency must be positive, got $frequency"))
        0 < width < 1 ||
            throw(ArgumentError("the width must be between 0 and 1, got $width"))
        return new(Symbol(wave), amplitude, frequency, width, bias)
    end
end

outports(::SignalGenerator) = (Port(:out),)

# How far into a cycle it is, from 0 to 1. Each wave has its corners at 0 and `high_part`.
function cycle_part(b::SignalGenerator, t)
    early = b.wave === :triangle ? 0.25 : b.wave === :sawtooth ? 0.5 : 0.0
    return mod(b.frequency * t + early, 1.0)
end
high_part(b::SignalGenerator) = b.wave === :square ? b.width : 0.5

function outputs!(y, b::SignalGenerator, x, z, u, t)
    p = cycle_part(b, t)
    shape = b.wave === :sine ? sinpi(2p) :
            b.wave === :square ? (p < b.width ? 1.0 : -1.0) :
            b.wave === :triangle ? 1 - 4 * abs(p - 0.5) : 2p - 1
    y[1][] = b.bias + b.amplitude * shape
    return nothing
end

condition_count(b::SignalGenerator) = b.wave === :sine ? 0 : 1
function conditions!(on, b::SignalGenerator, x, z, u, t)
    b.wave === :sine || (on[1] = cycle_part(b, t) < high_part(b))
    return nothing
end
# Short enough to meet every corner.
function largest_step(b::SignalGenerator)
    share = b.wave === :sine ? 0.1 : min(high_part(b), 1 - high_part(b)) / 2
    return share / b.frequency
end

"""
    Noise(deviation = 1.0, period = 0.1; mean = 0.0, kind = "normal", seed = 1, size = ())

Outputs a new random number every `period` seconds, and holds it in between. `deviation` is the
standard deviation. `kind` is `"normal"` or `"uniform"`. The same `seed` always gives the same numbers,
so runs can be compared; give each source of noise its own.

A sensor's noise density `N`, in units per √Hz, corresponds to a deviation of `N / sqrt(2 * period)`.

Ports: output `out`, of the given `size`, whose elements are independent.
"""
struct Noise{N} <: AbstractBlock
    deviation::Float64
    rate::Periodic
    mean::Float64
    uniform::Bool
    seed::Int
    size::Dims{N}

    function Noise(deviation::Real = 1.0, period::Real = 0.1; mean::Real = 0.0,
            kind::AbstractString = "normal", seed::Integer = 1, size::Dims{N} = ()) where {N}
        isfinite(deviation) && deviation >= 0 ||
            throw(ArgumentError("the deviation must be 0 or more, got $deviation"))
        kind in NOISES ||
            throw(ArgumentError("unknown kind `$kind`; use one of $(quoted_list(NOISES))"))
        seed >= 0 || throw(ArgumentError("the seed must be 0 or more, got $seed"))
        return new{N}(deviation, Periodic(period), mean, kind == "uniform", seed, size)
    end
end
const NOISES = ["normal", "uniform"]

outports(b::Noise) = (Port(:out; size = b.size),)
sample_time(b::Noise) = b.rate

# The state is that of the random numbers, in pieces that fit a Float64 exactly, and then the output.
const NOISE_PARTS = 4
function draw!(z, b::Noise, generator)
    for k in 1:prod(b.size)
        shape = b.uniform ? sqrt(12) * (rand(generator) - 0.5) : randn(generator)
        z[NOISE_PARTS + k] = b.mean + b.deviation * shape
    end
    for k in 1:NOISE_PARTS
        z[k] = (generator.state >> (32 * (k - 1))) % UInt32
    end
    return z
end
function initial_discrete(b::Noise)
    draw!(zeros(NOISE_PARTS + prod(b.size)), b, StableRNG(b.seed))
end
main_states(::Noise) = 0
function outputs!(y, b::Noise, x, z, u, t)
    (copyto!(y[1], 1, z, NOISE_PARTS + 1, prod(b.size)); nothing)
end
function update!(znext, b::Noise, x, z, u, t)
    generator = StableRNG(0)
    generator.state = sum(k -> UInt128(z[k]) << (32 * (k - 1)), 1:NOISE_PARTS)
    draw!(znext, b, generator)
    return nothing
end

"""
    Quantiser(interval = 0.1; size = ())

Rounds its input to the nearest multiple of `interval`, like a converter with a limited number of
bits: 10 bits over 5 V is an interval of `5 / 1024`.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct Quantiser{N} <: AbstractBlock
    interval::Float64
    size::Dims{N}

    function Quantiser(interval::Real = 0.1; size::Dims{N} = ()) where {N}
        isfinite(interval) && interval > 0 ||
            throw(ArgumentError("the interval must be positive, got $interval"))
        return new{N}(interval, size)
    end
end
inports(b::Quantiser) = (Port(:in; size = b.size),)
outports(b::Quantiser) = (Port(:out; size = b.size),)
function outputs!(y, b::Quantiser, x, z, u, t)
    (y[1] .= b.interval .* round.(u[1] ./ b.interval); nothing)
end
condition_count(b::Quantiser) = prod(b.size)
function conditions!(on, b::Quantiser, x, z, u, t)
    foreach(k -> on[k] = isodd(finite_or_zero(round(u[1][k] / b.interval))), eachindex(on))
end
finite_or_zero(v) = isfinite(v) ? v : zero(v)

"""
    Relay(on_point = 1.0, off_point = 0.0; on_value = 1.0, off_value = 0.0, size = ())

A switch that turns on when its input rises to `on_point`, and off when it falls to `off_point`. In
between it stays as it was, and it begins switched off there.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct Relay{N} <: AbstractBlock
    on_point::Float64
    off_point::Float64
    on_value::Float64
    off_value::Float64
    size::Dims{N}

    function Relay(on_point::Real = 1.0, off_point::Real = 0.0; on_value::Real = 1.0,
            off_value::Real = 0.0, size::Dims{N} = ()) where {N}
        off_point < on_point || throw(ArgumentError(
            "the switch-off point must be below the switch-on point; got $off_point and $on_point"))
        return new{N}(on_point, off_point, on_value, off_value, size)
    end
end
inports(b::Relay) = (Port(:in; size = b.size),)
outports(b::Relay) = (Port(:out; size = b.size),)
relay_value(b, on) = on ? b.on_value : b.off_value

# Whether each element is on is a continuous state that only events change.
initial_continuous(b::Relay) = zeros(prod(b.size))
function start!(x, z, b::Relay, u, t)
    (foreach(k -> x[k] = u[1][k] >= b.on_point, eachindex(x)); nothing)
end
function outputs!(y, b::Relay, x, z, u, t)
    (foreach(k -> y[1][k] = relay_value(b, x[k] > 0.5), eachindex(x)); nothing)
end
condition_count(b::Relay) = 2 * prod(b.size)
function conditions!(on, b::Relay, x, z, u, t)
    for k in eachindex(x)
        on[2k - 1], on[2k] = u[1][k] >= b.on_point, u[1][k] <= b.off_point
    end
end
event!(x, ::Relay, k, on, z, u, t) = (on && (x[(k + 1) ÷ 2] = isodd(k)); nothing)

"""
    Backlash(width = 1.0; size = ())

The play in gears or a linkage. The output stays where it is until its input has moved through the gap,
`width` in all, and is then pushed along at half of `width` behind it. It starts in the middle of the gap.
Where the input turns matters, so for exact results give `simulate` a small `maxstep`.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct Backlash{N} <: AbstractBlock
    width::Float64
    size::Dims{N}

    function Backlash(width::Real = 1.0; size::Dims{N} = ()) where {N}
        isfinite(width) && width >= 0 ||
            throw(ArgumentError("the width must be 0 or more, got $width"))
        return new{N}(width, size)
    end
end
inports(b::Backlash) = (Port(:in; size = b.size),)
outports(b::Backlash) = (Port(:out; size = b.size),)

# Memory, for each element: its output, and whether it was being pushed.
initial_discrete(b::Backlash) = zeros(2 * prod(b.size))
function start!(x, z, b::Backlash, u, t)
    foreach(k -> (z[2k - 1], z[2k]) = (u[1][k], 0), 1:prod(b.size))
end
function pushed_to(b::Backlash, z, k, u)
    clamp(z[2k - 1], u[1][k] - b.width / 2, u[1][k] + b.width / 2)
end
function outputs!(y, b::Backlash, x, z, u, t)
    (foreach(k -> y[1][k] = pushed_to(b, z, k, u), 1:prod(b.size)); nothing)
end
condition_count(b::Backlash) = prod(b.size)
function is_pushed(b::Backlash, z, k, u)
    y, low, high = z[2k - 1], u[1][k] - b.width / 2, u[1][k] + b.width / 2
    return low <= y <= high ? z[2k] > 0 && (y == low || y == high) : true
end
function conditions!(on, b::Backlash, x, z, u, t)
    (foreach(k -> on[k] = is_pushed(b, z, k, u), eachindex(on)); nothing)
end
function accept!(z, b::Backlash, x, u, t)
    for k in 1:prod(b.size)
        pushed = is_pushed(b, z, k, u)
        z[2k - 1], z[2k] = pushed_to(b, z, k, u), pushed
    end
end

# ---- Forms without memory, for trimming and linearising ----

linear_form(b::Union{Quantiser, Backlash}) = Gain(1; b.size)

# A relay as it would start.
struct RelayStart{N} <: AbstractBlock
    relay::Relay{N}
end
linear_form(b::Relay) = RelayStart(b)
inports(b::RelayStart) = inports(b.relay)
outports(b::RelayStart) = outports(b.relay)
function outputs!(y, b::RelayStart, x, z, u, t)
    (y[1] .= relay_value.(Ref(b.relay), u[1] .>= b.relay.on_point); nothing)
end

keep_state(::Union{Quantiser, Backlash, Relay}, x, z, y, u) = Float64[], Float64[]
restore_state!(x, z, ::Union{Quantiser, Backlash, Relay}, saved_x, saved_z, t) = nothing     # `start!` does this
