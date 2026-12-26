# Frequency and step responses of linear models, for plots.

# The poles as if continuous. A sampled pole at 0 acts within one sample, so it is left out.
function continuous_poles(l::LinearModel)
    l.period == 0 ? l.poles : [log(p) / l.period for p in l.poles if abs(p) > 1e-12]
end

# Below this, in rad/s, a pole is taken to be an integrator that rounding has moved.
const SLOWEST_POLE = 1e-6

# Frequencies that show everything the model does: a decade beyond the slowest and fastest
# pole or zero, with more points close to each of them, where a resonance can be narrow.
function response_frequencies(l::LinearModel)
    found = filter(>(SLOWEST_POLE), abs.(continuous_poles(l)))
    low, high = isempty(found) ? (0.1, 10.0) : extrema(found)
    for i in axes(l.C, 1), j in axes(l.B, 2)

        isempty(l.A) && break
        n = size(l.A, 1)
        zs = eigvals(
            [l.A l.B[:, j]; l.C[i, :]' l.D[i, j]], [Matrix(1.0I, n, n) zeros(n);
                                                    zeros(1, n + 1)])
        for z in zs
            s = l.period == 0 ? z :
                isfinite(z) && abs(z) > 1e-12 ? log(complex(z)) / l.period : NaN
            # Rounding turns zeros at infinity into very large ones.
            isfinite(s) && low / 100 < abs(s) < 100high && push!(found, abs(s))
        end
    end
    isempty(found) || ((low, high) = extrema(found))
    from, to = floor(log10(low) - 0.7), ceil(log10(high) + 0.7)
    points = exp10.(range(from, to; length = 400))
    near = exp10.(range(-5, -0.7; length = 25))
    for w in unique(w -> round(w; sigdigits = 6), found)
        append!(points, w .* (1 .- near), [w], w .* (1 .+ near))
    end
    # A sampled model has nothing new above half the sampling frequency.
    last = l.period == 0 ? exp10(to) : π / l.period
    filter!(w -> exp10(from) <= w <= last, points)
    l.period == 0 || push!(points, last)
    return unique!(sort!(points))
end

function response_at(l::LinearModel, w)
    isempty(l.A) && return complex(l.D)
    s = l.period == 0 ? complex(0, w) : cis(w * l.period)
    factors = lu(s * I - l.A; check = false)
    issuccess(factors) || return fill(complex(Inf), size(l.D))       # exactly at a pole
    return l.C * (factors \ complex(l.B)) + l.D
end

# The phase in degrees without jumps of 360. At low frequency a model acts like k / s^n,
# whose phase is known, so begin near that.
function continuous_phase(w, values)
    phase = [isfinite(v) && !iszero(v) ? rad2deg(angle(v)) : NaN for v in values]
    good = findall(isfinite, phase)
    length(good) < 2 && return phase
    a, b = good[1], good[2]
    n = -round(Int, log(abs(values[b] / values[a])) / log(w[b] / w[a]))
    k = real(values[a] * complex(0, w[a])^n)
    last = (k < 0 ? 180.0 : 0.0) - 90n
    for i in good
        # Half a turn could go either way, as at an undamped pole. Take it as down.
        last = phase[i] += 360 * ceil((last - phase[i]) / 360 - 0.5 - 1e-9)
    end
    return phase
end

"""
    frequency_response(l::LinearModel)
    frequency_response(l::LinearModel, frequency)

How the model responds to sine waves, for a Bode plot. `frequency` is a list in radians per
second; without it, a suitable one is chosen. The result has:

- `frequency`, in rad/s
- `response`, complex numbers
- `magnitude`, in decibels
- `phase`, in degrees, without jumps of 360

The last three are arrays with one row per frequency: `r.phase[k, output, input]`. For a sampled model,
frequencies stop at half the sampling frequency.

```julia
r = frequency_response(linearise(m))
r.magnitude[:, 1, 1]
```
"""
function frequency_response(l::LinearModel, frequency = nothing)
    chosen = response_frequencies(l)
    wanted = frequency === nothing ? chosen : Float64[w for w in frequency]
    all(w -> isfinite(w) && w > 0, wanted) ||
        throw(ArgumentError("frequencies must be positive"))
    l.period == 0 || all(<=(π / l.period * (1 + 1e-9)), wanted) ||
        throw(ArgumentError(
            "the model is sampled every $(l.period) s, so frequencies must not exceed $(π / l.period) rad/s"))
    # The phase is followed from low frequency up, so all points are needed on the way.
    w = sort!(unique([chosen; wanted]))
    place = [searchsortedfirst(w, v) for v in wanted]
    response = Array{ComplexF64}(undef, length(w), size(l.D)...)
    for (k, v) in enumerate(w)
        response[k, :, :] = response_at(l, v)
    end
    phase = mapslices(values -> continuous_phase(w, values), response; dims = 1)
    response = response[place, :, :]
    values = (; frequency = wanted, response,
        magnitude = 20 .* log10.(abs.(response)), phase = phase[place, :, :])
    return Measurements("Frequency response", values;
        frequency = "rad/s", magnitude = "dB", phase = "degrees")
end

# How long a step response needs, in seconds, to show what the model does.
function response_time(l::LinearModel)
    poles = filter(p -> abs(p) > SLOWEST_POLE, continuous_poles(l))
    growth = maximum(real, poles; init = 0.0)
    time = if growth > SLOWEST_POLE
        5 / growth
    else        # until each part has settled, or has gone round 30 times
        maximum(p -> min(6 / abs(real(p)), 60π / abs(imag(p))), poles; init = 0.0)
    end
    time > 0 || (time = isempty(l.A) ? 1.0 : 10.0)
    return max(round(time, RoundUp; sigdigits = 2), 20 * l.period)
end

"""
    step_response(l::LinearModel; stop = nothing)

How the outputs respond when one input steps from 0 to 1 at time 0, starting from rest. Values are
changes from the operating point. `stop` is in seconds; without it, a suitable time is chosen.

The result has `time`, and `response`, an array with one row per time:
`r.response[k, output, input]`. For a sampled model there is one row per sample.
"""
function step_response(l::LinearModel; stop::Union{Nothing, Real} = nothing)
    stop === nothing || (isfinite(stop) && stop > 0) ||
        throw(ArgumentError("`stop` must be a positive number of seconds, got $stop"))
    last = stop === nothing ? response_time(l) : Float64(stop)
    if l.period == 0
        # Enough points for the fastest oscillation, within reason.
        turns = maximum(p -> abs(imag(p)), continuous_poles(l); init = 0.0) * last / 2π
        count = clamp(ceil(Int, 30turns), 1000, 10_000)
        time = collect(range(0, last; length = count + 1))
        n, m = size(l.B)
        whole = exp([l.A l.B; zeros(m, n + m)] * (last / count))        # exact, as the input is constant
        A, B = whole[1:n, 1:n], whole[1:n, (n + 1):end]
    else
        time = l.period .* (0:floor(Int, last / l.period + 1e-9))
        A, B = l.A, l.B
    end
    response = Array{Float64}(undef, length(time), size(l.D)...)
    x = zeros(size(l.B))
    for k in eachindex(time)
        response[k, :, :] = l.C * x + l.D
        x = A * x + B
    end
    return Measurements(
        "Step response", (; time = collect(time), response); time = "s")
end
