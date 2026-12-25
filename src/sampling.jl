# When sampled blocks run: docs/design/001-engine.md, section 4.
#
# Time is counted in whole ticks of a base period that divides every sample period,
# so blocks at different rates never drift apart.

const MOST_SAMPLES = 10_000_000

"The base period of some sample periods, and each period as a number of ticks."
function common_ticks(periods)
    isempty(periods) && return 1 // 1, Int[]
    try
        base = reduce(gcd, periods)
        return base, [Int(p // base) for p in periods]
    catch e
        e isa Union{OverflowError,InexactError} || rethrow()
        throw(ArgumentError("the sample periods $(join(Float64.(periods), ", ")) s have no " *
            "practical common period; use simpler values, such as multiples of 0.001"))
    end
end

"Ticks from `t0` to `t1` at which some block runs, and their times. Every block runs at `t0`."
function sample_ticks(base, multiples, t0, t1)
    count(n) = (t1 - t0) / (n * Float64(base)) * (1 + 4eps())
    total = sum(count, multiples; init = 0.0)
    total <= MOST_SAMPLES || throw(ArgumentError("this run needs about $(round(total; sigdigits = 2)) " *
        "samples, and the limit is $MOST_SAMPLES; use a shorter run or longer sample periods"))
    ticks = Int[]
    for n in multiples
        append!(ticks, n .* (0:floor(Int, count(n))))
    end
    sort!(unique!(ticks))
    # One rounding only, so that tick 3 of 0.1 s is exactly 0.3.
    time(k) = min(t0 + Float64(Int128(k) * numerator(base)) / denominator(base), t1)
    return ticks, map(time, ticks)
end
