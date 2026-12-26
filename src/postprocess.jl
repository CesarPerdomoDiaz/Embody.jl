# Working with the signals of a run. A recorded signal is taken to be a straight line between
# its points, and to jump where a time appears twice. So the lengths of the solver's steps,
# which vary, make no difference to an average.

# The value at time t. At a jump, `after` chooses the side.
function value_at(time, values, t; after = true)
    k = after ? searchsortedlast(time, t) : searchsortedfirst(time, t)
    time[k] == t && return values[k]
    return line(time, values, after ? k : k - 1, t)
end
function line(time, values, k, t)
    values[k] + (t - time[k]) / (time[k + 1] - time[k]) * (values[k + 1] - values[k])
end

# The part of a signal between two times, or all of it.
function part_of(time, values, from, to)
    a, b = something(from, first(time)), something(to, last(time))
    first(time) <= a <= b <= last(time) || throw(ArgumentError(
        "the times must be in order and within the run, from $(first(time)) to $(last(time)) s; got $a and $b"))
    a == b && return [a], [value_at(time, values, a)]
    # Without a limit, everything recorded counts, also a jump at the very start or end.
    first_inside = from === nothing ? 1 : searchsortedlast(time, a) + 1
    last_inside = to === nothing ? length(time) : searchsortedfirst(time, b) - 1
    inside = first_inside:last_inside
    t, v = time[inside], values[inside]
    from === nothing || (pushfirst!(t, a); pushfirst!(v, value_at(time, values, a)))
    to === nothing || (push!(t, b); push!(v, value_at(time, values, b; after = false)))
    return t, v
end

function result_key(r::SimulationResult, name)
    haskey(r.names, name) ? r.names[name] : signal_key(r.slots, name)
end
function signal_slot(r::SimulationResult, name)
    key = result_key(r, name)
    key === nothing &&
        throw(ArgumentError("no signal named `$name`; the result has $(quoted_list([sort!(collect(keys(r.names))); keys(r)]))"))
    return r.slots[key]
end

# Apply `f(time, values)` to each element of a signal. The named tuples it returns become one, of
# numbers for a scalar signal and arrays for others.
function each_element(f, r::SimulationResult, name; from = nothing, to = nothing)
    slot = signal_slot(r, name)
    found = [f(part_of(r.time, view(r.values, i, :), from, to)...) for i in slot.range]
    slot.size == () && return only(found)
    return map(key -> reshape([getfield(x, key) for x in found], slot.size),
        NamedTuple{keys(first(found))}(keys(first(found))))
end

"""
    signal_at(result, name, t)

The value of a signal at a time between two steps too, on a straight line between them. `t` can be a list
of times, which gives an array whose first dimension is time. At a jump it is the value after it.
"""
function signal_at(r::SimulationResult, name::AbstractString, t::Real)
    first(r.time) <= t <= last(r.time) ||
        throw(ArgumentError("the run is from $(first(r.time)) to $(last(r.time)) s, so it has no value at $t s"))
    slot = signal_slot(r, name)
    found = [value_at(r.time, view(r.values, i, :), t) for i in slot.range]
    return slot.size == () ? only(found) : reshape(found, slot.size)
end
function signal_at(r::SimulationResult, name::AbstractString, times::AbstractVector{<:Real})
    resample_signals(r, times)[name]
end

"""
    resample_signals(result, step)
    resample_signals(result, times)

The same [`SimulationResult`](@ref) at evenly spaced times, `step` seconds apart, or at the given
`times`. Useful for tools that need even spacing. Jumps are no longer recorded on both sides.
"""
function resample_signals(r::SimulationResult, times::AbstractVector{<:Real})
    isempty(times) && throw(ArgumentError("give at least one time"))
    issorted(times) && first(r.time) <= first(times) && last(times) <= last(r.time) ||
        throw(ArgumentError(
            "the times must be in order, and within the run, from $(first(r.time)) to $(last(r.time)) s"))
    values = Matrix{Float64}(undef, size(r.values, 1), length(times))
    for (j, t) in enumerate(times)
        k = searchsortedlast(r.time, t)
        if k == length(r.time) || r.time[k] == t
            values[:, j] = view(r.values, :, k)
        else
            share = (t - r.time[k]) / (r.time[k + 1] - r.time[k])
            for i in axes(values, 1)
                values[i, j] = r.values[i, k] +
                               share * (r.values[i, k + 1] - r.values[i, k])
            end
        end
    end
    return SimulationResult(collect(Float64, times), values, r.slots, r.names)
end
function resample_signals(r::SimulationResult, step::Real)
    isfinite(step) && step > 0 ||
        throw(ArgumentError("the step must be a positive number of seconds, got $step"))
    return resample_signals(r,
        first(r.time) .+
        step .* (0:floor(Int, (last(r.time) - first(r.time)) / step * (1 + 1e-12))))
end

"""
    signal_statistics(result, name; from, to)

The `minimum`, `maximum`, `mean`, `rms` (root mean square), `std` (standard deviation) and
`peak_to_peak` of a signal between two times, by default the whole run.

They are over time, not over the recorded points: a solver takes many short steps where a signal
changes fast, and a plain average of the points would count those parts too much.
"""
function signal_statistics(r::SimulationResult, name::AbstractString; from = nothing, to = nothing)
    Measurements("Statistics of $name", each_element(statistics_of, r, name; from, to))
end

function statistics_of(time, values)
    low, high = extrema(values)
    whole = last(time) - first(time)
    whole > 0 || return (; minimum = low, maximum = high, mean = values[end],
        rms = abs(values[end]), std = 0.0, peak_to_peak = high - low)
    pieces(f) = sum(k -> (time[k + 1] - time[k]) * f(values[k], values[k + 1]), 1:(length(time) - 1)) /
                whole
    # Counted from the lowest value, so that a constant has a deviation of exactly 0.
    mean = low + pieces((a, b) -> (a - low + b - low) / 2)
    square(a, b) = (a^2 + a * b + b^2) / 3          # the average of a straight line squared
    return (; minimum = low, maximum = high, mean, rms = sqrt(pieces(square)),
        std = sqrt(pieces((a, b) -> square(a - mean, b - mean))), peak_to_peak = high - low)
end

"""
    step_info(result, name; from, to, initial, final, settling = 0.02)
    step_info(time, values; ...)
    step_info(linear_model)

How a signal goes from one value to another, like `stepinfo` in MATLAB:

- `rise_time`: from 10% to 90% of the way
- `settling_time`: until it stays within `settling` of the final value, as a share of the whole change
- `overshoot`, `undershoot`: beyond the final value, or back beyond the initial one, in percent of the change
- `peak`, `peak_time`: the value furthest in the direction of the change
- `initial`, `final`: by default the first and the last value

Times count from `from`, so give the time of the step: `step_info(out, "speed"; from = 1)`. What does not
exist, such as the rise time of a constant signal, is `NaN`.

For a [`LinearModel`](@ref) it is about a step at each input, with a row for each output and a column
for each input if there are several. The final value is exact.
"""
function step_info(
        r::SimulationResult, name::AbstractString; from = nothing, to = nothing, options...)
    found = each_element(
        (time, values) -> step_numbers(time, values; options...), r, name; from, to)
    return Measurements("Step response of $name", found; STEP_UNITS...)
end
function step_info(time::AbstractVector{<:Real}, values::AbstractVector{<:Real}; options...)
    Measurements("Step response", step_numbers(time, values; options...); STEP_UNITS...)
end
const STEP_UNITS = (rise_time = "s", settling_time = "s", overshoot = "%",
    undershoot = "%", peak_time = "s")

function step_numbers(time::AbstractVector{<:Real}, values::AbstractVector{<:Real};
        initial::Real = first(values), final::Real = last(values), settling::Real = 0.02)
    length(time) == length(values) && !isempty(time) && issorted(time) ||
        throw(ArgumentError("give as many values as times, and the times in order"))
    0 < settling < 1 ||
        throw(ArgumentError("`settling` must be between 0 and 1, such as 0.02 for 2%"))
    change = final - initial
    if !isfinite(change) || abs(change) <= 1e-12 * max(abs(initial), abs(final))
        return (; rise_time = NaN, settling_time = NaN, overshoot = NaN, undershoot = NaN,
            peak = NaN, peak_time = NaN, initial = float(initial), final = float(final))
    end
    way = (values .- initial) ./ change             # from 0 to 1
    crossing(k, level) = time[k] +
                         (level - way[k]) / (way[k + 1] - way[k]) * (time[k + 1] - time[k])
    function reach(level)
        k = findfirst(>=(level), way)
        return k === nothing ? NaN : k == 1 ? float(time[1]) : crossing(k - 1, level)
    end
    k = findlast(w -> abs(w - 1) > settling, way)
    settled = k === nothing ? time[1] :
              k == length(way) ? NaN : crossing(k, way[k] > 1 ? 1 + settling : 1 - settling)
    top = argmax(way)
    return (; rise_time = reach(0.9) - reach(0.1), settling_time = settled - time[1],
        overshoot = 100 * max(0.0, way[top] - 1),
        undershoot = 100 * max(0.0, -minimum(way)), peak = float(values[top]), peak_time = float(time[top] -
                                                                                                 time[1]),
        initial = float(initial), final = float(final))
end

function step_info(l::LinearModel; stop = nothing, settling::Real = 0.02)
    s = step_response(l; stop)
    unstable = any(p -> l.period == 0 ? real(p) >= 0 : abs(p) >= 1, l.poles)
    final = unstable ? fill(NaN, size(l.D)) :
            isempty(l.A) ? l.D :
            l.period == 0 ? l.D - l.C * (l.A \ l.B) : l.D + l.C * ((I - l.A) \ l.B)
    title(i, j) = "Step response from $(l.inputs[j]) to $(l.outputs[i])"
    found = [Measurements(title(i, j),
                 step_numbers(s.time, s.response[:, i, j];
                     initial = 0.0, final = final[i, j], settling); STEP_UNITS...)
             for i in axes(l.D, 1), j in axes(l.D, 2)]
    return length(found) == 1 ? only(found) : found
end

"""
    spectrum(result, name; from, to, window = "hann")

How strongly a signal contains each frequency, by a Fourier transform. The result has `frequency` in
hertz, and `amplitude`, with one row per frequency: a sine wave of height 2 shows as about 2 at its frequency.

The signal is first resampled evenly. `window` is `"hann"`, which suits most signals, or `"none"`,
which is exact if the time holds whole periods. Choose `from` after any start-up.
"""
function spectrum(r::SimulationResult, name::AbstractString; from = nothing,
        to = nothing, window::AbstractString = "hann")
    window in ("hann", "none") ||
        throw(ArgumentError("`window` must be \"hann\" or \"none\", got `$window`"))
    slot = signal_slot(r, name)
    a, b = Float64(something(from, first(r.time))), Float64(something(to, last(r.time)))
    a < b ||
        throw(ArgumentError("a spectrum needs some time, but `from` is not before `to`"))
    # At least as fine as the recorded points are on average.
    points = count(t -> a <= t <= b, r.time)
    n = nextpow(2, clamp(4points, 1024, 2^17))
    even = resample_signals(
        SimulationResult(r.time, r.values[slot.range, :], Dict{String, SignalSlot}()),
        a .+ (b - a) / n .* (0:(n - 1)))
    weights = window == "hann" ? [(1 - cospi(2k / n)) / 2 for k in 0:(n - 1)] : ones(n)
    half = n ÷ 2
    amplitude = Matrix{Float64}(undef, half, length(slot.range))
    for i in axes(amplitude, 2)
        values = even.values[i, :]
        # Without its average, which would leak into the lowest frequencies.
        average = sum(values) / n
        found = fourier(complex.((values .- average) .* weights))
        amplitude[:, i] = 2 .* abs.(view(found, 1:half)) ./ sum(weights)
        amplitude[1, i] = abs(average)
    end
    values = (; frequency = collect((0:(half - 1)) ./ (b - a)),
        amplitude = reshape(amplitude, half, slot.size...))
    return Measurements("Spectrum of $name", values; frequency = "Hz")
end

# The discrete Fourier transform of a list whose length is a power of 2.
function fourier(x::Vector{ComplexF64})
    n = length(x)
    n == 1 && return copy(x)
    a, b = fourier(x[1:2:end]), fourier(x[2:2:end])
    turned = [cispi(-2 * (k - 1) / n) * b[k] for k in eachindex(b)]
    return [a .+ turned; a .- turned]
end

"""
    compare_results(a, b, name; other = name)

The difference of a signal between two results, `a` minus `b`, at the times of `a` that both have. `other` is
the name of the signal in `b`. The result has `time`, `difference`, the `largest` difference without its sign,
and `at`, when that is. Use it to compare settings, solvers, or a changed model.

Where a signal jumps at slightly different times in the two, the difference is briefly large.
"""
function compare_results(a::SimulationResult, b::SimulationResult,
        name::AbstractString; other::AbstractString = name)
    one, two = signal_slot(a, name), signal_slot(b, other)
    one.size == two.size ||
        throw(ArgumentError("`$name` is a $(describe_size(one.size)), but `$other` is a $(describe_size(two.size))"))
    keep = findall(t -> first(b.time) <= t <= last(b.time), a.time)
    isempty(keep) && throw(ArgumentError("the two runs have no time in common"))
    before_jump(k) = k < length(a.time) && a.time[k + 1] == a.time[k]
    difference = [a.values[i, k] -
                  value_at(b.time, view(b.values, j, :), a.time[k]; after = !before_jump(k))
                  for k in keep, (i, j) in zip(one.range, two.range)]
    worst = argmax(abs.(difference))
    values = (;
        time = a.time[keep], difference = reshape(difference, length(keep), one.size...),
        largest = abs(difference[worst]), at = a.time[keep[worst[1]]])
    return Measurements("Difference of $name", values; time = "s", at = "s")
end

# ---- With Plots.jl, for those who have it: plot(out, "speed", "voltage") ----

function element_labels(name, size)
    size == () ? [String(name)] :
    ["$name[$(join(Tuple(k), ", "))]" for k in vec(CartesianIndices(size))]
end

@recipe function plot_result(r::SimulationResult, names...)
    chosen = String[name for entry in names
                    for name in (entry isa AbstractString ? (entry,) : entry)]
    isempty(chosen) &&
        throw(ArgumentError("name the signals to plot, such as plot(out, \"speed\"); keys(out) lists them"))
    xguide --> "Time (s)"
    for name in chosen
        slot = signal_slot(r, name)
        for (i, text) in zip(slot.range, element_labels(name, slot.size))
            @series begin
                label --> text
                r.time, r.values[i, :]
            end
        end
    end
end
