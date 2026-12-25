"""
    SimulationResult

Signals recorded by [`simulate`](@ref). `result.time` holds the times and
`result["block.port"]` the values: a vector for a scalar signal, otherwise an
array whose first dimension is time.

Where a signal jumps, the time appears twice, with the values before and after.
"""
struct SimulationResult
    time::Vector{Float64}
    values::Matrix{Float64}         # signal storage × time
    slots::Dict{String,SignalSlot}
end

Base.keys(r::SimulationResult) = sort!(collect(keys(r.slots)))
Base.show(io::IO, r::SimulationResult) = print(io, "SimulationResult with ",
    length(r.time), " time points from ", first(r.time), " to ", last(r.time), " s")

function Base.getindex(r::SimulationResult, name::AbstractString)
    haskey(r.slots, name) || throw(ArgumentError(
        "no signal named `$name`; the result has $(quoted_list(keys(r)))"))
    slot = r.slots[name]
    return reshape(permutedims(r.values[slot.range, :]), length(r.time), slot.size...)
end

"""
    simulate(model; stop, start = 0.0, reltol = 1e-6, abstol = 1e-8,
             maxstep = (stop - start) / 50, save = nothing)

Simulate `model` from `start` to `stop` seconds and return a
[`SimulationResult`](@ref) holding every signal at every solver step.

Sampled blocks run at `start` and then at every multiple of their period after it.
Between samples their outputs stay constant.

The step size adapts to meet the relative and absolute error tolerances, and
never exceeds `maxstep`. Reduce `maxstep` for smoother plots, or if the solver
could step over a brief change. The model itself is not modified.

`save` is a list of the signals to keep, such as `["x.out", "scope.in"]`. By default
every signal is kept, which can use much memory in a large model or a long run.

When a block switches, such as a `Saturation` reaching its limit, the solver finds
the time and restarts there. If blocks switch back and forth without end, it takes
short steps of `maxstep / 20` instead.

`after_step` is a function called after every solver step. It can stop the run
early by throwing an exception.
"""
function simulate(m::Model; stop::Real, start::Real = 0.0, reltol::Real = 1e-6,
        abstol::Real = 1e-8, maxstep::Real = (stop - start) / 50, save = nothing,
        after_step = () -> nothing)
    isfinite(start) && isfinite(stop) && start < stop || throw(ArgumentError(
        "`stop` must be later than `start`, and both finite; got $start and $stop"))
    maxstep > 0 || throw(ArgumentError("`maxstep` must be positive, got $maxstep"))

    c = compile(m)
    saved, slots = choose_signals(c.slots, save)
    t0, t1 = Float64(start), Float64(stop)
    ticks, tick_times = sample_ticks(c.base, c.multiples, t0, t1)
    # The run is split into segments at the times where a signal may jump: when a
    # source switches, and when sampled blocks run.
    jumps = sort!(union(filter(t -> t0 < t <= t1, c.switch_times), filter(>(t0), tick_times)))
    ends = !isempty(jumps) && last(jumps) == t1 ? jumps : [jumps; t1]

    time, values = Float64[], Float64[]
    function record(x, t, seen_by_blocks = t)
        evaluate_outputs!(c, x, seen_by_blocks)
        push!(time, t)
        append!(values, saved === nothing ? c.signals : view(c.signals, saved))
        foreach(r -> run_accept!(r, t), c.runners)
    end

    # Handle conditions that have changed. An event may change `x`, which may set off
    # another, so repeat; a chain of more than a few would never end.
    function settle!(x, t)
        for _ in 1:10
            conditions_changed!(c, x, t)
            run_events!(c) || return
            c.x == x && return
            copyto!(x, c.x)
        end
    end

    # Evaluate the model just after a jump, running the sampled blocks that are due.
    next_tick = 1
    function record_jump(x, t)
        due = next_tick <= length(ticks) && tick_times[next_tick] == t
        due && set_due!(c, ticks[next_tick])
        settle!(x, t)
        record(x, t)
        if due
            update_states!(c)
            set_due!(c, nothing)
            next_tick += 1
        end
    end

    # This comes before the solver starts, because it needs the first samples.
    set_due!(c, 0)
    start_states!(c, t0)
    x_start = copy(c.x)
    conditions_changed!(c, x_start, t0)
    copyto!(c.was_on, c.on)
    record_jump(x_start, t0)

    # Within a segment, blocks never see its end time, only the instant before.
    # Otherwise the solver would use values from after the jump too early.
    from, limit = Ref(t0), Ref(prevfloat(first(ends)))
    seen(t) = clamp(t, from[], limit[])
    rhs!(dx, x, p, t) = evaluate_derivatives!(dx, c, x, seen(t))

    # Times that differ only by rounding, such as 0.3 and 0.1 + 0.2, are too close for
    # the solver, so it stops at the first and nothing changes until the second.
    stops = Float64[]
    for t in ends
        t - (isempty(stops) ? t0 : last(stops)) > 16eps(t) && push!(stops, t)
    end

    # The solver needs at least one state, so a model without any gets a dummy.
    has_states = !isempty(c.x)
    solver_rhs! = has_states ? rhs! : (dx, x, p, t) -> (fill!(dx, 0); nothing)
    longest = min(Float64(maxstep), c.largest_step)
    solver = init(ODEProblem(solver_rhs!, has_states ? x_start : [0.0], (t0, t1)), Tsit5();
        reltol, abstol, dtmax = longest, tstops = stops, maxiters = typemax(Int), calck = true,
        save_everystep = false, save_start = false, save_end = false, dense = false)
    states() = has_states ? solver.u : c.x
    x_between = copy(c.x)
    states_at(t) = has_states ? solver(x_between, t) : c.x

    # Whether a condition has changed at time t, and nothing has been done about it yet.
    changed_at(x, t) = conditions_changed!(c, x, seen(t))

    # Go back to a time during the last step. It must be a stop again if one was passed.
    function go_back!(t, stop)
        was_at_stop = solver.t >= stop
        change_t_via_interpolation!(solver, t)
        was_at_stop && add_tstop!(solver, stop)
        derivative_discontinuity!(solver, true)
    end

    function handle_event!(t)
        settle!(states(), seen(t))
        record(states(), t, seen(t))
        derivative_discontinuity!(solver, true)
    end

    # Record the step just made, unless a condition changed during it. A step across an
    # event mixes values from before and after, so find the time of the event, then
    # repeat the step to end there. Until then, blocks see only times before the event.
    event_time = Inf        # where the repeated step should end
    repeats = 0
    last_event = -Inf
    close_events = 0        # events in a row that were very close together
    quiet_steps = 0
    function finish_step!(segment_end)
        segment_limit = max(from[], prevfloat(segment_end))
        if !changed_at(states(), solver.t)
            record(states(), solver.t, seen(solver.t))
            repeats = 0
            quiet_steps += 1
            quiet_steps > 10 && solver.opts.force_dtmin && allow_errors!(false)
            if solver.t >= event_time
                event_time, limit[] = Inf, segment_limit
                changed_at(states(), solver.t) && handle_event!(solver.t)
            end
            return
        end

        before, after = solver.tprev, solver.t
        while true      # until there is no number between them
            middle = before + (after - before) / 2
            before < middle < after || break
            changed_at(states_at(middle), middle) ? (after = middle) : (before = middle)
        end
        quiet_steps = 0
        if repeats < 4 && !solver.opts.force_dtmin && after - solver.tprev > 1e-9 * longest
            repeats += 1
            go_back!(solver.tprev, segment_end)
            add_tstop!(solver, after)
            event_time, limit[] = after, max(from[], prevfloat(after))
            return
        end

        close_events = after - last_event < 1e-4 * longest ? close_events + 1 : 0
        # Switching back and forth without end, as dry friction or on-off control can.
        # Its error never gets small, so accept that, take short steps, and do not go back.
        close_events > 20 && allow_errors!(true)
        if solver.opts.force_dtmin
            after = solver.t
        else
            record(states_at(before), after, seen(before))
            after < solver.t && go_back!(after, segment_end)
        end
        last_event, repeats, event_time, limit[] = after, 0, Inf, segment_limit
        handle_event!(after)
    end

    function allow_errors!(allowed)
        solver.opts.dtmin = allowed ? longest / 20 : usual_dtmin
        solver.opts.force_dtmin = allowed
        close_events = 0
    end

    usual_dtmin = solver.opts.dtmin
    next_stop = 1
    for (k, segment_end) in enumerate(ends)
        limit[] = max(from[], prevfloat(segment_end))
        if next_stop <= length(stops) && stops[next_stop] == segment_end
            next_stop += 1
            while solver.t < segment_end
                step!(solver)
                status = check_error(solver)
                status in (ReturnCode.Default, ReturnCode.Success) && all(isfinite, solver.u) ||
                    error("simulation failed at t = $(solver.t) s ($status). A signal may be " *
                        "growing without limit, or changing too fast for the tolerances")
                finish_step!(segment_end)
                after_step()
            end
        end
        insorted(segment_end, jumps) ? record_jump(states(), segment_end) :
            last(time) < segment_end && record(states(), segment_end)
        from[] = segment_end
        # The derivative the solver saved belongs to the old segment.
        k < length(ends) && derivative_discontinuity!(solver, true)
    end
    return SimulationResult(time, reshape(values, :, length(time)), slots)
end

# Where to find the chosen signals, and their new places when only those are kept.
choose_signals(slots, ::Nothing) = nothing, slots
function choose_signals(slots, names)
    saved, kept = Int[], Dict{String,SignalSlot}()
    for name in names
        haskey(slots, name) || throw(ArgumentError(
            "cannot save `$name`: there is no such signal; the model has $(quoted_list(sort!(collect(keys(slots)))))"))
        slot = slots[name]
        kept[name] = SignalSlot(length(saved) .+ (1:length(slot.range)), slot.size)
        append!(saved, slot.range)
    end
    return saved, kept
end

"""
    save_csv(path, result, names = keys(result))

Write signals from a [`SimulationResult`](@ref) to a CSV file, replacing any file
already there: one row per time, and one column per number, such as `x.out[2]`.
"""
function save_csv(path::AbstractString, r::SimulationResult, names = keys(r))
    columns, headings = Vector{Float64}[], String[]
    for name in names
        values = reshape(r[name], length(r.time), :)
        shape = r.slots[name].size
        for (k, index) in enumerate(CartesianIndices(shape))
            push!(columns, values[:, k])
            push!(headings, isempty(shape) ? name : "$name[$(join(Tuple(index), ';'))]")
        end
    end
    open(path, "w") do io
        println(io, join(["time"; headings], ","))
        for k in eachindex(r.time)
            println(io, join([r.time[k]; [c[k] for c in columns]], ","))
        end
    end
    return nothing
end
