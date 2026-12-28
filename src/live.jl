# Keeping a run in step with the clock, and with someone who watches and controls it:
# docs/design/004-live.md.

"""
What a run shares with the outside while it goes on: how fast it goes, whether it is paused, the keys that
are held down, and what has been recorded so far. Every run has one.
"""
mutable struct LiveRun
    const pace::Float64             # seconds of the model for each real second; 0 is as fast as possible
    @atomic paused::Bool
    @atomic stopping::Bool
    const lock::ReentrantLock       # held while anything below is read or changed from another task
    keys::Set{String}               # held down now, in lower case
    since_s::Float64                # the real time, and the time of the model, that belong together
    sinceTime_s::Float64
    behind_s::Float64               # real seconds lost because the computer was too slow
    time::Vector{Float64}           # as recorded so far
    values::Vector{Float64}
    slots::Dict{String, SignalSlot}
    names::Dict{String, String}
    started::Bool
end
function LiveRun(pace::Real = 0.0)
    isfinite(pace) && pace >= 0 ||
        throw(ArgumentError("the pace must be 0 or more, got $pace"))
    LiveRun(pace, false, false, ReentrantLock(), Set{String}(), NaN, NaN, 0.0,
        Float64[], Float64[], Dict{String, SignalSlot}(), Dict{String, String}(), false)
end

now_seconds() = time_ns() / 1e9
is_held(live::LiveRun, key) = lock(() -> key in live.keys, live.lock)
function set_keys!(live::LiveRun, keys)
    lock(() -> (live.keys = Set{String}(lowercase.(keys)); nothing), live.lock)
end

# Longer steps would make a live plot, and what a pilot sees, jerky.
live_step(live::LiveRun) = live.pace > 0 ? 0.02 * live.pace : Inf

"Wait until it is time for `t`. Returns whether the run should go on."
function keep_pace!(live::LiveRun, t)
    function restart_clock!()
        live.since_s, live.sinceTime_s = now_seconds(), t
    end
    if @atomic live.paused
        while (@atomic live.paused) && !(@atomic live.stopping)
            sleep(0.02)
        end
        restart_clock!()
    end
    (@atomic live.stopping) && return false
    live.pace > 0 || return true
    isnan(live.since_s) && restart_clock!()
    while !(@atomic live.stopping)
        ahead_s = live.since_s + (t - live.sinceTime_s) / live.pace - now_seconds()
        if ahead_s < -0.25        # too slow; do not rush to catch up afterwards
            live.behind_s -= ahead_s
            restart_clock!()
        end
        ahead_s > 0.001 || break
        sleep(min(ahead_s, 0.05))
    end
    yield()                     # the tasks that receive data and keys
    return !(@atomic live.stopping)
end

"The last `window_s` seconds of a run that is still going on, or `nothing` before it has begun."
function recent_result(live::LiveRun, window_s)
    lock(live.lock) do
        (live.started && !isempty(live.time)) || return nothing
        firstRow = searchsortedfirst(live.time, last(live.time) - window_s)
        width = length(live.values) ÷ length(live.time)
        return SimulationResult(live.time[firstRow:end],
            reshape(live.values[((firstRow - 1) * width + 1):end], width, :), live.slots, live.names)
    end
end
