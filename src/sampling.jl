# When sampled blocks run: docs/design/001-engine.md, section 4.
#
# Time is counted in whole ticks of a base period that divides every sample period,
# so blocks at different rates never drift apart.

const MOST_SAMPLES = 10_000_000

"The base period of some sample periods, and each period as a number of ticks."
function common_ticks(periods)
    isempty(periods) && return 1 // 1, Int[]
    try
        base_s = reduce(gcd, periods)
        return base_s, [Int(period // base_s) for period in periods]
    catch err
        err isa Union{OverflowError, InexactError} || rethrow()
        throw(ArgumentError("the sample periods $(join(Float64.(periods), ", ")) s have no " *
                            "practical common period; use simpler values, such as multiples of 0.001"))
    end
end

"""
Ticks from `t0` to `t1` at which some block runs, and their times. Every block runs at `t0`. For a run that goes
on from an earlier one, `now` is where it goes on, and only later ticks are given.
"""
function sample_ticks(base_s, multiples, t0, t1, now = t0)
    count(multiple) = (t1 - t0) / (multiple * Float64(base_s)) * (1 + 4eps())
    total = sum(count, multiples; init = 0.0)
    total <= MOST_SAMPLES ||
        throw(ArgumentError("this run needs about $(round(total; sigdigits = 2)) " *
                            "samples, and the limit is $MOST_SAMPLES; use a shorter run or longer sample periods"))
    ticks = Int[]
    for multiple in multiples
        done = now == t0 ? 0 :
               max(0, floor(Int, (now - t0) / (multiple * Float64(base_s))) - 1)
        append!(ticks, multiple .* (done:floor(Int, count(multiple))))
    end
    sort!(unique!(ticks))
    now == t0 || filter!(k -> tick_time(base_s, k, t0, t1) > now + 16eps(now), ticks)
    return ticks, [tick_time(base_s, k, t0, t1) for k in ticks]
end

# One rounding only, so that tick 3 of 0.1 s is exactly 0.3.
function tick_time(base_s, k, t0, t1)
    min(t0 + Float64(Int128(k) * numerator(base_s)) / denominator(base_s), t1)
end

"Times from `t0` to `t1` every `step` seconds, which must fit the sample periods. The last step may be shorter."
function step_times(step, base_s, multiples, t0, t1, now = t0)
    stepLength_s = Periodic(step).period
    isempty(multiples) || isinteger(base_s // stepLength_s) ||
        throw(ArgumentError("the step of $(Float64(stepLength_s)) s does not " *
                            "fit the sample times; use $(Float64(base_s)) s divided by a whole number"))
    count = (t1 - t0) / Float64(stepLength_s)
    count <= MOST_SAMPLES || throw(ArgumentError(
        "this run needs about $(round(count; sigdigits = 2)) steps, and the limit is $MOST_SAMPLES; use a longer step"))
    times = [tick_time(stepLength_s, k, t0, t1) for k in 0:floor(Int, count * (1 + 4eps()))]
    now == t0 || (times = [now; filter(>(now + 16eps(now)), times)])
    t1 - last(times) > 16eps(t1) ? push!(times, t1) : (times[end] = t1)
    return times
end
