const ANTI_WINDUP = ["back-calculation", "clamping", "none"]

"""
    PID(Kp, Ki = 0, Kd = 0; period = 0, filter = 100, lower = -Inf, upper = Inf,
        anti_windup = "back-calculation", tracking = 0, size = ())

A controller that acts on an error: `Kp + Ki / s + Kd * filter * s / (s + filter)`. With a
`period` in seconds it is sampled; otherwise it is continuous.

- `filter` smooths the derivative, in radians per second. Higher is closer to a true
  derivative, and passes more noise. A sampled block accepts `Inf`.
- `lower` and `upper` limit the output.
- `anti_windup` stops the integral from growing while the output is at a limit.
  `"back-calculation"` pulls it back by `tracking` times what the limit cuts off, and
  `"clamping"` holds it while the error would push further. In a continuous block it slows
  to a stop as the output goes 1% too far (of the range, or of the only limit), because
  stopping at once could make it switch on and off without end. A `tracking` of 0 chooses
  a value: `Ki / Kp`, or else `sqrt(Ki / Kd)`, or else `filter`.

The sampled form adds to its integral after each sample (forward Euler), so the output uses the
errors up to the sample before. The derivative uses the present error (backward Euler).

A gain that is 0 needs no state. The states are the integral, already multiplied by `Ki`, and then
that of the derivative filter.

Ports: input `in`, the error, and output `out`, both of the given `size`.
"""
struct PID{R <: SampleTime, N} <: AbstractBlock
    kp::Float64
    ki::Float64
    kd::Float64
    filter::Float64
    lower::Float64
    upper::Float64
    anti_windup::String
    tracking::Float64           # as given
    pull::Float64               # what is used
    rate::R
    size::Dims{N}

    function PID(Kp::Real, Ki::Real = 0, Kd::Real = 0; period::Real = 0,
            filter::Real = 100, lower::Real = -Inf,
            upper::Real = Inf, anti_windup::AbstractString = "back-calculation",
            tracking::Real = 0, size::Dims{N} = ()) where {N}
        all(isfinite, (Kp, Ki, Kd)) ||
            throw(ArgumentError("the gains must be finite, got $Kp, $Ki and $Kd"))
        rate = iszero(period) ? Continuous() : Periodic(period)
        filter > 0 && (isfinite(filter) || rate isa Periodic) || throw(ArgumentError(
            "the derivative filter must be positive, and finite unless the block is sampled; got $filter"))
        lower < upper ||
            throw(ArgumentError("the lower limit must be below the upper limit, got $lower and $upper"))
        anti_windup in ANTI_WINDUP ||
            throw(ArgumentError("unknown anti-windup `$anti_windup`; use one of $(quoted_list(ANTI_WINDUP))"))
        isfinite(tracking) && tracking >= 0 ||
            throw(ArgumentError("`tracking` must be 0 or more, got $tracking"))
        pull = tracking > 0 ? tracking :
               Kp != 0 ? abs(Ki / Kp) : Kd != 0 ? sqrt(abs(Ki / Kd)) : filter
        # Pulling back by more than the whole excess in one sample would overshoot.
        rate isa Periodic && (pull = min(pull, 1 / Float64(rate.period)))
        return new{typeof(rate), N}(
            Kp, Ki, Kd, filter, lower, upper, anti_windup, tracking, pull, rate, size)
    end
end

inports(b::PID) = (Port(:in; size = b.size),)
outports(b::PID) = (Port(:out; size = b.size),)
feedthrough(b::PID) = (b.kp != 0 || b.kd != 0,)
sample_time(b::PID) = b.rate
pid_states(b::PID) = zeros(((b.ki != 0) + (b.kd != 0)) * prod(b.size))
initial_continuous(b::PID{Continuous}) = pid_states(b)
initial_discrete(b::PID{Periodic}) = pid_states(b)

# How fast the filter follows, per second. For a sampled one, over a whole sample.
filter_gain(b::PID{Continuous}) = b.filter
filter_gain(b::PID{Periodic}) = 1 / (1 / b.filter + Float64(b.rate.period))

# For element k: the output before limiting, and the derivative part of it. `s` holds the states.
function pid_parts(b::PID, s, error, k)
    integral = b.ki != 0 ? s[k] : zero(eltype(s))
    slope = b.kd != 0 ?
            filter_gain(b) * (b.kd * error - s[(b.ki != 0) * prod(b.size) + k]) :
            zero(error)
    return b.kp * error + integral + slope, slope
end

function pid_outputs!(y, b, s, u)
    for k in eachindex(IndexLinear(), y)
        y[k] = clamp(first(pid_parts(b, s, u[k], k)), b.lower, b.upper)
    end
end
outputs!(y, b::PID{Continuous}, x, z, u, t) = pid_outputs!(y[1], b, x, u[1])
outputs!(y, b::PID{Periodic}, x, z, u, t) = pid_outputs!(y[1], b, z, u[1])

# How much of the integral's rate remains when the output is `excess` beyond a limit.
integral_share(::PID{Periodic}, excess) = excess > 0 ? 0.0 : 1.0
function integral_share(b::PID{Continuous}, excess)
    excess > 0 || return 1.0
    range = isfinite(b.upper - b.lower) ? b.upper - b.lower :
            abs(isfinite(b.upper) ? b.upper : b.lower)
    return max(0.0, 1 - excess / (0.01 * (range > 0 ? range : 1.0)))
end

function pid_rates!(ds, b, s, u)
    n = prod(b.size)
    for k in 1:n
        wanted, slope = pid_parts(b, s, u[k], k)
        if b.ki != 0
            rate = b.ki * u[k]
            if b.anti_windup == "back-calculation"
                rate += b.pull * (clamp(wanted, b.lower, b.upper) - wanted)
            elseif b.anti_windup == "clamping"
                rate *= integral_share(b, rate > 0 ? wanted - b.upper : b.lower - wanted)
            end
            ds[k] = rate
        end
        b.kd != 0 && (ds[(b.ki != 0) * n + k] = slope)
    end
end
derivatives!(dx, b::PID{Continuous}, x, z, u, t) = pid_rates!(dx, b, x, u[1])
function update!(znext, b::PID{Periodic}, x, z, u, t)
    pid_rates!(znext, b, z, u[1])
    T = Float64(b.rate.period)
    for k in eachindex(z)
        znext[k] = z[k] + T * znext[k]
    end
end

# At a limit the output bends.
condition_count(b::PID{Continuous}) = b.lower == -Inf && b.upper == Inf ? 0 : 2prod(b.size)
function conditions!(on, b::PID{Continuous}, x, z, u, t)
    for k in 1:(length(on) ÷ 2)
        wanted, _ = pid_parts(b, x, u[1][k], k)
        on[2k - 1], on[2k] = wanted > b.upper, wanted < b.lower
    end
end
