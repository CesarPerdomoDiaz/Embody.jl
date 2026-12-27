# Continuous blocks that depend on how their input has changed.

"""
    Derivative(filter = 0.01; size = ())

The rate of change of its input. An exact derivative would need the future and
magnifies noise, so this one lags behind by about `filter` seconds, like
`s / (filter * s + 1)`. A smaller value is closer to exact, but slower to simulate.

Where possible, avoid it: the input of an [`Integrator`](@ref) is already the exact
derivative of its output.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct Derivative{N} <: AbstractBlock
    filter::Float64
    size::Dims{N}

    function Derivative(filter::Real = 0.01; size::Dims{N} = ()) where {N}
        isfinite(filter) && filter > 0 ||
            throw(ArgumentError("the filter time must be positive, got $filter"))
        return new{N}(filter, size)
    end
end

inports(b::Derivative) = (Port(:in; size = b.size),)
outports(b::Derivative) = (Port(:out; size = b.size),)
initial_continuous(b::Derivative) = zeros(prod(b.size))
start!(x, z, ::Derivative, u, t) = (copyto!(x, u[1]); nothing)   # no jump at the start

function slope!(result, b::Derivative, x, u)
    for k in eachindex(x)
        result[k] = (u[1][k] - x[k]) / b.filter
    end
end
outputs!(y, b::Derivative, x, z, u, t) = (slope!(y[1], b, x, u); nothing)
derivatives!(dx, b::Derivative, x, z, u, t) = (slope!(dx, b, x, u); nothing)

"""
    RateLimiter(falling, rising; size = ())

Follows its input, but changes by no more than `rising` and no less than `falling`
per second. `falling` is normally negative: `RateLimiter(-2, 2)`.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct RateLimiter{N} <: AbstractBlock
    falling::Float64
    rising::Float64
    size::Dims{N}

    function RateLimiter(falling::Real, rising::Real; size::Dims{N} = ()) where {N}
        falling <= 0 <= rising || throw(ArgumentError(
            "the falling rate must be 0 or less and the rising rate 0 or more; got $falling and $rising"))
        return new{N}(falling, rising, size)
    end
end

inports(b::RateLimiter) = (Port(:in; size = b.size),)
outports(b::RateLimiter) = (Port(:out; size = b.size),)

# Memory: the time of the last step, then for each element its output and whether it
# was being limited.
initial_discrete(b::RateLimiter) = zeros(1 + 2 * prod(b.size))

function start!(x, z, b::RateLimiter, u, t)
    z[1] = t
    for k in 1:prod(b.size)
        z[2k], z[2k + 1] = u[1][k], 0
    end
end

# The range the output can reach by time t.
function reach(b::RateLimiter, z, k, t)
    passed = max(t - z[1], 0)
    # An infinite rate means no limit, even when no time has passed.
    limit(rate) = isinf(rate) ? rate : z[2k] + rate * passed
    return limit(b.falling), limit(b.rising)
end

function outputs!(y, b::RateLimiter, x, z, u, t)
    for k in 1:prod(b.size)
        y[1][k] = clamp(u[1][k], reach(b, z, k, t)...)
    end
    return nothing
end

resume!(z, ::RateLimiter, time_off) = (z[1] += time_off; nothing)

condition_count(b::RateLimiter) = prod(b.size)
function limited(b::RateLimiter, z, k, u, t)
    t > z[1] || return z[2k + 1] > 0      # no time has passed, so nothing has changed
    low, high = reach(b, z, k, t)
    return !(low <= u[1][k] <= high)
end
function conditions!(on, b::RateLimiter, x, z, u, t)
    (foreach(k -> on[k] = limited(b, z, k, u, t), eachindex(on)); nothing)
end

function accept!(z, b::RateLimiter, x, u, t)
    for k in 1:prod(b.size)
        now_limited = limited(b, z, k, u, t)
        z[2k] = clamp(u[1][k], reach(b, z, k, t)...)
        z[2k + 1] = now_limited
    end
    z[1] = t
    return nothing
end

"""
    TimeDelay(delay; x0 = 0.0)

Outputs what its input was `delay` seconds earlier, and `x0` until then. `x0` also sets
the signal size. For a delay in a sampled controller, use [`UnitDelay`](@ref).

The solver takes no step longer than `delay`, so a very short delay is slow to simulate.

Ports: input `in` and output `out`, both the size of `x0`.
"""
struct TimeDelay{V} <: AbstractBlock
    delay::Float64
    x0::V

    function TimeDelay(delay::Real; x0::Union{Real, AbstractArray{<:Real}} = 0.0)
        isfinite(delay) && delay > 0 ||
            throw(ArgumentError("the delay must be positive, got $delay"))
        v = parameter(x0)
        return new{typeof(v)}(delay, v)
    end
end

inports(b::TimeDelay) = (Port(:in; size = size(b.x0)),)
outports(b::TimeDelay) = (Port(:out; size = size(b.x0)),)
feedthrough(::TimeDelay) = (false,)
largest_step(b::TimeDelay) = b.delay

# Memory: a list of entries, each holding a time, the number of jumps so far, and the
# input. A jump has two entries with the same time.
entry_length(b::TimeDelay) = 2 + length(b.x0)
entry_time(b, z, k) = z[(k - 1) * entry_length(b) + 1]
entry_jumps(b, z, k) = z[(k - 1) * entry_length(b) + 2]
entry_value(b, z, k, i) = z[(k - 1) * entry_length(b) + 2 + i]

function accept!(z, b::TimeDelay, x, u, t)
    n = length(z) ÷ entry_length(b)
    if n >= 2 && entry_time(b, z, n) == entry_time(b, z, n - 1) == t
        copyto!(z, length(z) - length(b.x0) + 1, u[1], 1, length(b.x0))
        return nothing
    end
    jumps = n == 0 ? 1.0 : entry_jumps(b, z, n) + (entry_time(b, z, n) == t)
    push!(z, t, jumps)
    append!(z, vec(u[1]))
    return nothing
end

function resume!(z, b::TimeDelay, time_off)
    for k in 1:entry_length(b):length(z)
        z[k] += time_off
    end
end

# The last entry at or before time t, or 0.
function last_entry(b::TimeDelay, z, t)
    low, high = 0, length(z) ÷ entry_length(b) + 1
    while high - low > 1
        middle = (low + high) ÷ 2
        entry_time(b, z, middle) <= t ? (low = middle) : (high = middle)
    end
    return low
end

function outputs!(y, b::TimeDelay, x, z, u, t)
    past = t - b.delay
    k, n = last_entry(b, z, past), length(z) ÷ entry_length(b)
    if k == 0
        y[1] .= b.x0
        return nothing
    end
    # A smooth curve through up to two entries on each side, but never across a jump.
    same(j) = 1 <= j <= n && entry_jumps(b, z, j) == entry_jumps(b, z, k)
    from = to = k           # with nothing later to draw a line to, hold the value
    if same(k + 1)
        # Entries very close together would magnify rounding errors.
        gap = entry_time(b, z, k + 1) - entry_time(b, z, k)
        apart(j) = entry_time(b, z, j + 1) - entry_time(b, z, j) > gap / 100
        from = same(k - 1) && apart(k - 1) ? k - 1 : k
        to = same(k + 2) && apart(k + 1) ? k + 2 : k + 1
    end
    for i in 1:length(b.x0)
        total = zero(eltype(y[1]))
        for j in from:to
            weight = 1.0
            for other in from:to
                other == j || (weight *= (past - entry_time(b, z, other)) /
                           (entry_time(b, z, j) - entry_time(b, z, other)))
            end
            # Adding differences keeps a constant signal exactly constant.
            total += weight * (entry_value(b, z, j, i) - entry_value(b, z, k, i))
        end
        y[1][i] = entry_value(b, z, k, i) + total
    end
    return nothing
end

# A jump in the input comes out again after the delay, so the solver must stop there.
condition_count(::TimeDelay) = 1
function conditions!(on, b::TimeDelay, x, z, u, t)
    k = last_entry(b, z, t - b.delay)
    on[1] = k > 0 && isodd(entry_jumps(b, z, k))
    return nothing
end

# ---- Forms without memory, for trimming and linearising ----

# While it is not limiting, a rate limiter passes its input on unchanged.
linear_form(b::RateLimiter) = Gain(1; b.size)
keep_state(::RateLimiter, x, z, y, u) = Float64[], Float64[]
restore_state!(x, z, ::RateLimiter, saved_x, saved_z, t) = nothing    # `start!` does this

# A delay of T seconds, approximated by (6 - 2Ts) / (6 + 4Ts + T²s²). This is close for
# signals slower than about 1/T radians per second. Each element has two states, the
# output y and w, which in a steady state is 6y/T.
struct SmoothDelay{V} <: AbstractBlock
    delay::Float64
    x0::V
end

linear_form(b::TimeDelay) = SmoothDelay(b.delay, b.x0)
inports(b::SmoothDelay) = (Port(:in; size = size(b.x0)),)
outports(b::SmoothDelay) = (Port(:out; size = size(b.x0)),)
feedthrough(::SmoothDelay) = (false,)
initial_continuous(b::SmoothDelay) = [v for y in b.x0 for v in (y, 6y / b.delay)]

function outputs!(y, ::SmoothDelay, x, z, u, t)
    for k in eachindex(y[1])
        i = LinearIndices(y[1])[k]
        y[1][k] = x[2i - 1]
    end
end
function derivatives!(dx, b::SmoothDelay, x, z, u, t)
    T = b.delay
    for i in 1:length(b.x0)
        y, w, input = x[2i - 1], x[2i], u[1][i]
        dx[2i - 1] = w - (4y + 2input) / T
        dx[2i] = 6 * (input - y) / T^2
    end
end

function keep_state(b::TimeDelay, x, z, y, u)
    [v for (now, input) in zip(y[1], u[1]) for v in (now, (4now + 2input) / b.delay)],
    Float64[]
end

# One entry in the memory: the output as it was when the run began.
function restore_state!(x, z, b::TimeDelay, saved_x, saved_z, t)
    resize!(z, 0)
    append!(z, t - b.delay, 0.0, saved_x[1:2:end])
    return nothing
end
