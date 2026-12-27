# Frequency and step responses of linear models, for plots.

# The poles as if continuous. A sampled pole at 0 acts within one sample, so it is left out.
function continuous_poles(system::LinearModel)
    system.period == 0 ? system.poles :
    [log(pole) / system.period for pole in system.poles if abs(pole) > 1e-12]
end

# Below this, in rad/s, a pole is taken to be an integrator that rounding has moved.
const SLOWEST_POLE = 1e-6

# Frequencies that show everything the model does: a decade beyond the slowest and fastest
# pole or zero, with more points close to each of them, where a resonance can be narrow.
function response_frequencies(system::LinearModel)
    found = filter(>(SLOWEST_POLE), abs.(continuous_poles(system)))
    low, high = isempty(found) ? (0.1, 10.0) : extrema(found)
    for i in axes(system.C, 1), j in axes(system.B, 2)

        isempty(system.A) && break
        stateCount = size(system.A, 1)
        zeroValues = eigvals(
            [system.A system.B[:, j]; system.C[i, :]' system.D[i, j]], [Matrix(1.0I, stateCount, stateCount) zeros(stateCount);
                                                                        zeros(1, stateCount +
                                                                                 1)])
        for z in zeroValues
            exponent = system.period == 0 ? z :
                       isfinite(z) && abs(z) > 1e-12 ? log(complex(z)) / system.period : NaN
            # Rounding turns zeros at infinity into very large ones.
            isfinite(exponent) && low / 100 < abs(exponent) < 100high &&
                push!(found, abs(exponent))
        end
    end
    isempty(found) || ((low, high) = extrema(found))
    from, to = floor(log10(low) - 0.7), ceil(log10(high) + 0.7)
    points = exp10.(range(from, to; length = 400))
    near = exp10.(range(-5, -0.7; length = 25))
    for frequency in unique(frequency -> round(frequency; sigdigits = 6), found)
        append!(points, frequency .* (1 .- near), [frequency], frequency .* (1 .+ near))
    end
    # A sampled model has nothing new above half the sampling frequency.
    last = system.period == 0 ? exp10(to) : π / system.period
    filter!(frequency -> exp10(from) <= frequency <= last, points)
    system.period == 0 || push!(points, last)
    return unique!(sort!(points))
end

function response_at(system::LinearModel, frequency)
    isempty(system.A) && return complex(system.D)
    exponent = system.period == 0 ? complex(0, frequency) : cis(frequency * system.period)
    factors = lu(exponent * I - system.A; check = false)
    issuccess(factors) || return fill(complex(Inf), size(system.D))       # exactly at a pole
    return system.C * (factors \ complex(system.B)) + system.D
end

# The phase in degrees without jumps of 360. At low frequency a model acts like k / s^n,
# whose phase is known, so begin near that.
function continuous_phase(frequencies, values)
    phase = [isfinite(value) && !iszero(value) ? rad2deg(angle(value)) : NaN
             for value in values]
    good = findall(isfinite, phase)
    length(good) < 2 && return phase
    a, b = good[1], good[2]
    order = -round(Int, log(abs(values[b] / values[a])) /
                        log(frequencies[b] / frequencies[a]))
    k = real(values[a] * complex(0, frequencies[a])^order)
    last = (k < 0 ? 180.0 : 0.0) - 90order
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

The last three are arrays with one row per frequency: `result.phase[k, output, input]`. For a sampled model,
frequencies stop at half the sampling frequency.

```julia
result = frequency_response(linearise(model))
result.magnitude[:, 1, 1]
```
"""
function frequency_response(system::LinearModel, frequency = nothing)
    chosen = response_frequencies(system)
    wanted = frequency === nothing ? chosen : Float64[given for given in frequency]
    all(given -> isfinite(given) && given > 0, wanted) ||
        throw(ArgumentError("frequencies must be positive"))
    system.period == 0 || all(<=(π / system.period * (1 + 1e-9)), wanted) ||
        throw(ArgumentError(
            "the model is sampled every $(system.period) s, so frequencies must not exceed $(π / system.period) rad/s"))
    # The phase is followed from low frequency up, so all points are needed on the way.
    given = sort!(unique([chosen; wanted]))
    place = [searchsortedfirst(given, value) for value in wanted]
    response = Array{ComplexF64}(undef, length(given), size(system.D)...)
    for (k, value) in enumerate(given)
        response[k, :, :] = response_at(system, value)
    end
    phase = mapslices(values -> continuous_phase(given, values), response; dims = 1)
    response = response[place, :, :]
    values = (; frequency = wanted, response,
        magnitude = 20 .* log10.(abs.(response)), phase = phase[place, :, :])
    return Measurements("Frequency response", values;
        frequency = "rad/s", magnitude = "dB", phase = "degrees")
end

# How long a step response needs, in seconds, to show what the model does.
function response_time(system::LinearModel)
    poles = filter(pole -> abs(pole) > SLOWEST_POLE, continuous_poles(system))
    growth = maximum(real, poles; init = 0.0)
    time = if growth > SLOWEST_POLE
        5 / growth
    else        # until each part has settled, or has gone round 30 times
        maximum(pole -> min(6 / abs(real(pole)), 60π / abs(imag(pole))), poles; init = 0.0)
    end
    time > 0 || (time = isempty(system.A) ? 1.0 : 10.0)
    return max(round(time, RoundUp; sigdigits = 2), 20 * system.period)
end

"""
    step_response(l::LinearModel; stop = nothing)

How the outputs respond when one input steps from 0 to 1 at time 0, starting from rest. Values are
changes from the operating point. `stop` is in seconds; without it, a suitable time is chosen.

The result has `time`, and `response`, an array with one row per time:
`result.response[k, output, input]`. For a sampled model there is one row per sample.
"""
function step_response(system::LinearModel; stop::Union{Nothing, Real} = nothing)
    stop === nothing || (isfinite(stop) && stop > 0) ||
        throw(ArgumentError("`stop` must be a positive number of seconds, got $stop"))
    last = stop === nothing ? response_time(system) : Float64(stop)
    if system.period == 0
        # Enough points for the fastest oscillation, within reason.
        turns = maximum(pole -> abs(imag(pole)), continuous_poles(system); init = 0.0) *
                last / 2π
        count = clamp(ceil(Int, 30turns), 1000, 10_000)
        time = collect(range(0, last; length = count + 1))
        stateCount, inputCount = size(system.B)
        whole = exp([system.A system.B; zeros(inputCount, stateCount + inputCount)] *
                    (last / count))        # exact, as the input is constant
        A, B = whole[1:stateCount, 1:stateCount], whole[1:stateCount, (stateCount + 1):end]
    else
        time = system.period .* (0:floor(Int, last / system.period + 1e-9))
        A, B = system.A, system.B
    end
    response = Array{Float64}(undef, length(time), size(system.D)...)
    x = zeros(size(system.B))
    for k in eachindex(time)
        response[k, :, :] = system.C * x + system.D
        x = A * x + B
    end
    return Measurements(
        "Step response", (; time = collect(time), response); time = "s")
end
