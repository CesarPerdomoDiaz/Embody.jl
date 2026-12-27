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
    since::Float64                  # the real time, and the time of the model, that belong together
    since_time::Float64
    behind::Float64                 # real seconds lost because the computer was too slow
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
is_held(l::LiveRun, key) = lock(() -> key in l.keys, l.lock)
function set_keys!(l::LiveRun, keys)
    lock(() -> (l.keys = Set{String}(lowercase.(keys)); nothing), l.lock)
end

# Longer steps would make a live plot, and what a pilot sees, jerky.
live_step(l::LiveRun) = l.pace > 0 ? 0.02 * l.pace : Inf

"Wait until it is time for `t`. Returns whether the run should go on."
function keep_pace!(l::LiveRun, t)
    function restart_clock!()
        l.since, l.since_time = now_seconds(), t
    end
    if @atomic l.paused
        while (@atomic l.paused) && !(@atomic l.stopping)
            sleep(0.02)
        end
        restart_clock!()
    end
    (@atomic l.stopping) && return false
    l.pace > 0 || return true
    isnan(l.since) && restart_clock!()
    while !(@atomic l.stopping)
        ahead = l.since + (t - l.since_time) / l.pace - now_seconds()
        if ahead < -0.25        # too slow; do not rush to catch up afterwards
            l.behind -= ahead
            restart_clock!()
        end
        ahead > 0.001 || break
        sleep(min(ahead, 0.05))
    end
    yield()                     # the tasks that receive data and keys
    return !(@atomic l.stopping)
end

"The last `window` seconds of a run that is still going on, or `nothing` before it has begun."
function recent_result(l::LiveRun, window)
    lock(l.lock) do
        (l.started && !isempty(l.time)) || return nothing
        first_row = searchsortedfirst(l.time, last(l.time) - window)
        width = length(l.values) ÷ length(l.time)
        return SimulationResult(l.time[first_row:end],
            reshape(l.values[((first_row - 1) * width + 1):end], width, :), l.slots, l.names)
    end
end
