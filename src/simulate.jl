"""
    SimulationResult

Signals recorded by [`simulate`](@ref). `result.time` holds the times and
`result["block.port"]` the values: a vector for a scalar signal, otherwise an
array whose first dimension is time. The port can be left out if there is only one, so
`result["speed"]` is the signal of an `Outport` named `speed`. A signal with a name of its
own, given in the editor or with [`name_signal!`](@ref), is found by that too.

Where a signal jumps, the time appears twice, with the values before and after.
"""
struct SimulationResult
    time::Vector{Float64}
    values::Matrix{Float64}         # signal storage × time
    slots::Dict{String, SignalSlot}
    names::Dict{String, String}      # a name given to a signal => its key in `slots`
end
function SimulationResult(time, values, slots)
    SimulationResult(time, values, slots, Dict{String, String}())
end

Base.keys(r::SimulationResult) = sort!(collect(keys(r.slots)))
function Base.show(io::IO, r::SimulationResult)
    print(io, "SimulationResult with ",
        length(r.time), " time points from ", first(r.time), " to ", last(r.time), " s")
end
function Base.show(io::IO, ::MIME"text/plain", r::SimulationResult)
    title = "Simulation result: $(counted(length(r.time), "time point")) from " *
            "$(neat(first(r.time))) to $(neat(last(r.time))) s"
    # An input has the same values as the output it is connected to, so list them together.
    groups = Dict{UnitRange{Int}, Vector{String}}()
    foreach(name -> push!(get!(groups, r.slots[name].range, String[]), name), keys(r))
    for (name, key) in r.names
        # With `save`, the signal it names may not have been kept.
        haskey(r.slots, key) && push!(groups[r.slots[key].range], name)
    end
    function row(range, names)
        k = something(findfirst(endswith(".out"), names), 1)
        size, values = r.slots[names[k]].size, view(r.values, range, :)
        others = filter(!=(names[k]), unique(names))
        sort!(others; by = name -> !haskey(r.names, name))      # names given by the user first
        return [
            names[k], join(first(others, 3), ", ") * (length(others) > 3 ? ", ..." : ""),
            size == () ? "" : describe_size(size), neat(minimum(values)),
            neat(maximum(values)), size == () ? neat(values[end]) : ""]
    end
    rows = sort!([row(range, names) for (range, names) in groups]; by = first)
    lines = table_lines(["Signal", "Also called", "Size", "Smallest", "Largest", "Final"],
        rows; right = 4:6, most = most_rows(io))
    isempty(rows) || push!(lines, "",
        "  Get the values with result[$(repr(rows[1][1]))], and the times with result.time")
    print_lines(io, [title; ""; lines])
end

function Base.getindex(r::SimulationResult, name::AbstractString)
    slot = signal_slot(r, name)
    return reshape(permutedims(r.values[slot.range, :]), length(r.time), slot.size...)
end

"""
    simulate(model; stop, start = 0.0, reltol = 1e-6, abstol = 1e-8,
             maxstep = (stop - start) / 50, save = nothing, from = nothing)
    simulate(model; stop, method = "stiff", ...)
    simulate(model; stop, step, method = "rk4", ...)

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

`method = "stiff"` uses a solver for models that mix very fast and very slow parts, such as a
quick actuator on a slow aircraft. The usual one, `"variable"`, must then take tiny
steps throughout. In other models `"variable"` is normally faster.

With `step`, every step has that length instead, in seconds. A run then takes a fixed
amount of work and gives the same numbers each time, as in a real-time program, but
the error is not controlled: compare with a shorter step. `method` is `"euler"`,
`"heun"` or `"rk4"`, using 1, 2 or 4 evaluations per step. The step must divide the
sample periods of the model. Switches take effect at the next step.

`from` is an [`OperatingPoint`](@ref) to begin at, found by [`findop`](@ref),
[`trim`](@ref) or [`operating_point`](@ref).

`inputs` drives the `Inport` blocks of the top diagram. It is either

- a matrix whose first column is time, with the inputs after it in the order of their blocks;
- or pairs, such as `["elevator" => (t, u), "gust" => t -> sin(2t), "flaps" => 0.1]`. For
  a vector input, `u` has one row for each time.

Values are joined by straight lines, or held until the next time with
`interpolate = false`. A time given twice makes a jump. Before the first time and after the
last, the nearest value is used. These are whole values, not changes: they replace what an
operating point says about the same input. Any other `Inport` keeps the value of the operating
point, or 0.

`after_step` is a function called after every solver step. It can stop the run
early by throwing an exception.
"""
simulate(m::Model; options...) = first(run_simulation(m; options...))

# Returns the result, the compiled model as it is at the end, and the inputs that had data.
function run_simulation(m::Model; stop::Real, start::Real = 0.0, reltol::Real = 1e-6,
        abstol::Real = 1e-8, maxstep::Real = (stop - start) / 50, save = nothing,
        step::Union{Nothing, Real} = nothing, method::Union{Nothing, AbstractString} = nothing, from = nothing,
        inputs = nothing, interpolate::Bool = true, after_step = () -> nothing)
    isfinite(start) && isfinite(stop) && start < stop || throw(ArgumentError(
        "`stop` must be later than `start`, and both finite; got $start and $stop"))
    maxstep > 0 || throw(ArgumentError("`maxstep` must be positive, got $maxstep"))

    driven, knots = String[], Float64[]
    if inputs !== nothing
        m, driven = connect_inputs(m, inputs, interpolate)
        knots = filter(t -> start < t < stop, input_times(m))
    end
    method === nothing && (method = step === nothing ? "variable" : "rk4")
    step === nothing && !(method in VARIABLE_METHODS) &&
        throw(ArgumentError(method in FIXED_METHODS ?
                            "method `$method` needs a `step`" :
                            "unknown method `$method`; use one of $(quoted_list([VARIABLE_METHODS; FIXED_METHODS]))"))
    c = compile(m)
    given = named_signals(m)
    saved, slots = choose_signals(c.slots, save, given)
    filter!(((_, key),) -> haskey(slots, key), given)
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
        keep_signals!(c)
    end

    # Handle conditions that have changed. An event may change `x`, which may set off
    # another, so repeat; a chain of more than a few would never end.
    function settle!(x, t)
        for _ in 1:10
            conditions_changed!(c, x, t, :decide)
            run_events!(c)
            c.x == x && return      # an event or an enabled subsystem may have changed it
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
        finish_moment!(c)
    end

    # This comes before the solver starts, because it needs the first samples.
    from === nothing || restore_point!(c, from, t0; except = driven)
    set_due!(c, 0)
    start_states!(c, t0)
    x_start = copy(c.x)
    conditions_changed!(c, x_start, t0, :decide)
    copyto!(c.was_on, c.on)
    record_jump(x_start, t0)
    finish() = SimulationResult(time, reshape(values, :, length(time)), slots, given), c,
    driven

    if step !== nothing
        times = step_times(step, c.base, c.multiples, t0, t1)
        c.largest_step >= Float64(Periodic(step).period) || throw(ArgumentError(
            "the step must not exceed $(c.largest_step) s, the shortest time delay in the model"))
        advance! = fixed_step(method, length(c.x))
        for (t, next) in zip(times, times[2:end])
            # Until the step ends, blocks see only times before anything switches.
            k = searchsortedfirst(jumps, nextfloat(t))
            jumping = k <= length(jumps) && jumps[k] <= next
            limit = max(t, prevfloat(jumping ? jumps[k] : next))
            advance!(
                (dx, x, t) -> evaluate_derivatives!(dx, c, x, min(t, limit); trying = true),
                x_start, t, next - t)
            all(isfinite, x_start) ||
                error("simulation failed at t = $next s. A signal may be growing " *
                      "without limit, or the step may be too long; try a shorter one")
            if !isempty(c.controls) && conditions_changed!(c, x_start, limit)
                # A subsystem that was switched off during the step holds what it had at the start of it.
                settle!(x_start, limit)
                record(x_start, next, limit)
                finish_moment!(c)
                jumping && record_jump(x_start, next)
            elseif jumping || conditions_changed!(c, x_start, next)
                record(x_start, next, limit)
                record_jump(x_start, next)
            else
                record(x_start, next)
            end
            after_step()
        end
        return finish()
    end

    # Within a segment, blocks never see its end time, only the instant before.
    # Otherwise the solver would use values from after the jump too early.
    since, limit = Ref(t0), Ref(prevfloat(first(ends)))
    seen(t) = clamp(t, since[], limit[])
    rhs!(dx, x, p, t) = evaluate_derivatives!(dx, c, x, seen(t); trying = true)

    # Times that differ only by rounding, such as 0.3 and 0.1 + 0.2, are too close for
    # the solver, so it stops at the first and nothing changes until the second.
    stops = Float64[]
    for t in ends
        t - (isempty(stops) ? t0 : last(stops)) > 16eps(t) && push!(stops, t)
    end
    # Times when an input's slope changes are only places to end a step.
    apart(t, others) = (k = searchsortedfirst(others, t);
        all(j -> !checkbounds(Bool, others, j) || abs(others[j] - t) > 16eps(t), (
            k - 1, k)))
    filter!(t -> t - t0 > 16eps(t) && apart(t, stops), knots)

    # The solver needs at least one state, so a model without any gets a dummy.
    has_states = !isempty(c.x)
    solver_rhs! = has_states ? rhs! : (dx, x, p, t) -> (fill!(dx, 0); nothing)
    longest = min(Float64(maxstep), c.largest_step)
    stiff = method == "stiff" && has_states
    jac, tgrad = stiff ? rate_slopes(c, seen) : (nothing, nothing)
    solver = init(
        ODEProblem(
            ODEFunction{true}(solver_rhs!; jac, tgrad), has_states ? x_start :
                                                        [0.0], (t0, t1)),
        stiff ? Rodas5P() : Tsit5();
        reltol, abstol, dtmax = longest, tstops = sort!([stops; knots]),
        maxiters = typemax(Int), calck = true,
        save_everystep = false, save_start = false, save_end = false, dense = false)
    states() = has_states ? solver.u : c.x
    x_between = copy(c.x)
    states_at(t) = has_states ? solver(x_between, t) : c.x

    # Whether a condition has changed at time t, and nothing has been done about it yet.
    changed_at(x, t) = conditions_changed!(c, x, seen(t))

    # Go back to a time during the last step. It must be a stop again if one was passed.
    function go_back!(t, stop)
        was_at_stop = solver.t >= stop
        passed = view(knots, searchsortedfirst(knots, nextfloat(t)):searchsortedlast(knots, solver.t))
        change_t_via_interpolation!(solver, t)
        was_at_stop && add_tstop!(solver, stop)
        foreach(knot -> add_tstop!(solver, knot), passed)
        derivative_discontinuity!(solver, true)
    end

    function handle_event!(t)
        settle!(states(), seen(t))
        record(states(), t, seen(t))
        finish_moment!(c)
        derivative_discontinuity!(solver, true)
    end

    # Record the step just made, unless a condition changed during it. A step across an
    # event mixes values from before and after, so find the time of the event, then
    # repeat the step to end there. Until then, blocks see only times before the event.
    event_time = Inf        # where the repeated step should end
    repeats = 0
    last_crossing = -Inf
    close_crossings = 0     # found in a row, very close together, also while repeating a step
    quiet_steps = 0
    function finish_step!(segment_end)
        segment_limit = max(since[], prevfloat(segment_end))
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
        # Switching back and forth without end, as dry friction or on-off control can.
        # Its error never gets small, so accept that, take short steps, and do not go back.
        close_crossings = abs(after - last_crossing) < 1e-4 * longest ?
                          close_crossings + 1 : 0
        last_crossing = after
        close_crossings > 60 && allow_errors!(true)
        if repeats < 4 && !solver.opts.force_dtmin && after - solver.tprev > 1e-9 * longest
            repeats += 1
            go_back!(solver.tprev, segment_end)
            add_tstop!(solver, after)
            event_time, limit[] = after, max(since[], prevfloat(after))
            return
        end

        if solver.opts.force_dtmin
            after = solver.t
        else
            record(states_at(before), after, seen(before))
            after < solver.t && go_back!(after, segment_end)
        end
        repeats, event_time, limit[] = 0, Inf, segment_limit
        handle_event!(after)
    end

    function allow_errors!(allowed)
        solver.opts.dtmin = allowed ? longest / 20 : usual_dtmin
        solver.opts.force_dtmin = allowed
        close_crossings = 0
    end

    usual_dtmin = solver.opts.dtmin
    next_stop = 1
    for (k, segment_end) in enumerate(ends)
        limit[] = max(since[], prevfloat(segment_end))
        if next_stop <= length(stops) && stops[next_stop] == segment_end
            next_stop += 1
            while solver.t < segment_end
                step!(solver)
                status = check_error(solver)
                status in (ReturnCode.Default, ReturnCode.Success) &&
                all(isfinite, solver.u) ||
                    error("simulation failed at t = $(solver.t) s ($status). A signal may be " *
                          "growing without limit, or changing too fast for the tolerances")
                finish_step!(segment_end)
                after_step()
            end
        end
        insorted(segment_end, jumps) ? record_jump(states(), segment_end) :
        last(time) < segment_end && record(states(), segment_end)
        since[] = segment_end
        # The derivative the solver saved belongs to the old segment.
        k < length(ends) && derivative_discontinuity!(solver, true)
    end
    return finish()
end

# How the derivatives change with the states and with time, for the stiff solver, from small
# differences. The solver's own version would also compare values from the two sides of a
# switch, see an almost infinite slope there, and take tiny steps.
function rate_slopes(c, seen)
    n = length(c.x)
    here, there, trial, on = zeros(n), zeros(n), zeros(n), copy(c.on)
    function start!(x, t)
        evaluate_derivatives!(here, c, x, seen(t))
        copyto!(on, current_conditions(c))
        copyto!(trial, x)
    end
    # Fill `column`, given a small change, or return false if that crosses a switch.
    function compare!(column, t, change)
        evaluate_derivatives!(there, c, trial, t)
        current_conditions(c) == on || return false
        column .= (there .- here) ./ change
        return true
    end
    function by_state!(J, x, p, t)
        start!(x, t)
        fill!(J, 0)
        for k in 1:n
            h = sqrt(eps()) * max(1, abs(x[k]))
            for change in (h, -h)
                trial[k] = x[k] + change
                compare!(view(J, :, k), seen(t), trial[k] - x[k]) && break
            end
            trial[k] = x[k]
        end
    end
    function by_time!(dT, x, p, t)
        start!(x, t)
        fill!(dT, 0)
        now, h = seen(t), sqrt(eps()) * max(1, abs(t))
        for later in (now + h, now - h)
            seen(later) == later && compare!(dT, later, later - now) && break
        end
    end
    return by_state!, by_time!
end

const VARIABLE_METHODS = ["variable", "stiff"]
const FIXED_METHODS = ["euler", "heun", "rk4"]

# A function that moves `x` from time t to t + h in one step.
function fixed_step(method, n)
    method in FIXED_METHODS ||
        throw(ArgumentError("unknown method `$method`; with a `step`, use one of $(quoted_list(FIXED_METHODS))"))
    k1, k2, k3, k4, trial = ntuple(_ -> zeros(n), 5)
    return function (rate!, x, t, h)
        rate!(k1, x, t)
        if method == "euler"
            x .+= h .* k1
        elseif method == "heun"
            rate!(k2, trial .= x .+ h .* k1, t + h)
            x .+= h / 2 .* (k1 .+ k2)
        else
            rate!(k2, trial .= x .+ h / 2 .* k1, t + h / 2)
            rate!(k3, trial .= x .+ h / 2 .* k2, t + h / 2)
            rate!(k4, trial .= x .+ h .* k3, t + h)
            x .+= h / 6 .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
        end
        return nothing
    end
end

# Where to find the chosen signals, and their new places when only those are kept.
choose_signals(slots, ::Nothing, given) = nothing, slots
function choose_signals(slots, names, given)
    saved, kept = Int[], Dict{String, SignalSlot}()
    for name in names
        key = haskey(given, name) ? given[name] : signal_key(slots, name)
        key === nothing && throw(ArgumentError(
            "cannot save `$name`: there is no such signal; the model has $(quoted_list(sort!(collect(keys(slots)))))"))
        slot = slots[key]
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
        shape = signal_slot(r, name).size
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
