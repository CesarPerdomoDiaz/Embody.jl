# A number added to an element of a signal, or put in its place, right after it is
# computed. Trimming and linearising use this to act on a wire.
mutable struct SignalChange
    const index::Int
    const value::Float64
    const replace::Bool
    before::Float64                 # the signal without this change
end

# One block with views of everything it reads and writes. Keeping the views and
# the clock here lets a block run without allocating memory.
#
# Evaluating a model has a `mode`, which matters only for blocks that a `Gate` can stop:
#   :step    no gate changes, as within a solver step
#   :decide  gates follow their signals, and blocks notice that they stop, start or go on
#   :follow  gates follow their signals, without any memory of it, for trimming and linearising
struct BlockRunner{B <: AbstractBlock, Y, X, Z, U, C}
    block::B
    y::Y
    dx::X
    x::X
    z::Z
    znext::Z
    u::U
    clock::Base.RefValue{Float64}
    every::Int                      # ticks between samples, 0 if continuous, -1 if at each trigger
    on::C                           # its conditions now
    due::Base.RefValue{Bool}        # whether to run now; always true unless sampled
    signals::Vector{Float64}        # the storage that `y` is part of
    changes::Vector{SignalChange}   # made to the outputs, normally none
    gate::Gate                      # whether it runs at all
    range::UnitRange{Int}           # its outputs in the storage
    kept::Vector{Float64}           # all signals as last recorded
    starting::Base.RefValue{Bool}   # it has not run yet, or not since a reset
    fresh::Base.RefValue{Bool}      # its conditions have not been evaluated since
end

# A block that does not run keeps its last outputs, which stay in storage.
function run_outputs!(r::BlockRunner, mode::Symbol)
    if !r.gate.active
        if is_reset_output(r.block) && !r.gate.on
            fill!(view(r.signals, r.range), 0)
        elseif mode === :follow
            copyto!(r.signals, first(r.range), r.kept, first(r.range), length(r.range))
            change_outputs!(r)
        end
        return nothing
    end
    r.due[] || return nothing
    compute_outputs!(r)
    if mode === :decide && r.starting[]
        start!(r.x, r.z, r.block, r.u, r.clock[])
        compute_outputs!(r)
        r.starting[], r.fresh[] = false, true
    end
    return nothing
end

function compute_outputs!(r::BlockRunner)
    outputs!(r.y, r.block, r.x, r.z, r.u, r.clock[])
    change_outputs!(r)
end
function change_outputs!(r::BlockRunner)
    for change in r.changes
        change.before = r.signals[change.index]
        r.signals[change.index] = change.replace ? change.value :
                                  change.before + change.value
    end
    return nothing
end

# This runs before every block that the gate controls.
function run_outputs!(r::BlockRunner{GateControl}, mode::Symbol)
    mode === :step && return nothing
    g, outer, positive = r.block.gate, r.gate.active, r.u[1][] > 0
    if mode === :follow
        g.on = positive && !is_triggered(g)
        g.active = outer && g.on
        return nothing
    end
    was_active = g.active
    if outer && is_triggered(g)
        g.on = !g.first && positive != g.before &&
               (g.runs === :either || g.runs === (positive ? :rising : :falling))
    elseif outer
        # States from an operating point are not reset when a run begins.
        positive && !g.on && !g.first && g.resets_states && reset_members!(g)
        g.on, g.first = positive, false
    end
    g.active = outer && g.on
    if g.active && !was_active
        time_off = r.clock[] - g.stopped
        time_off > 0 && foreach(m -> resume_block!(m, time_off), g.members)
    elseif was_active && !g.active
        g.stopped = r.clock[]
        # The solver may have tried values since the last time that counted.
        foreach(
            m -> copyto!(
                m.signals, first(m.range), m.kept, first(m.range), length(m.range)), g.members)
    end
    return nothing
end

resume_block!(r::BlockRunner, time_off) = resume!(r.z, r.block, time_off)

reset_members!(g::Gate) = foreach(reset_block!, g.members)
function reset_block!(r::BlockRunner)
    copyto!(r.x, initial_continuous(r.block))
    z = initial_discrete(r.block)
    length(z) == length(r.z) || resize!(r.z, length(z))
    copyto!(r.z, z)
    r.starting[] = true
    return nothing
end
function reset_block!(r::BlockRunner{GateControl})
    g = r.block.gate
    g.on, g.active, g.first = false, false, true
    reset_members!(g)
end

function run_derivatives!(r::BlockRunner)
    (r.gate.active && derivatives!(r.dx, r.block, r.x, r.z, r.u, r.clock[]); nothing)
end

# Nothing happens in a block that does not run, nor when it starts.
function run_conditions!(r::BlockRunner, was_on, mode)
    r.gate.active || return (copyto!(r.on, was_on); nothing)
    conditions!(r.on, r.block, r.x, r.z, r.u, r.clock[])
    if mode === :decide && r.fresh[]
        copyto!(was_on, r.on)
        r.fresh[] = false
    end
    return nothing
end
function run_event!(r::BlockRunner, k)
    (event!(r.x, r.block, k, r.on[k], r.z, r.u, r.clock[]); nothing)
end
function run_trial!(r::BlockRunner, was_on)
    (r.gate.active && trial_state!(r.x, r.block, was_on); nothing)
end
function run_accept!(r::BlockRunner, t)
    (r.every == 0 && r.gate.active && accept!(r.z, r.block, r.x, r.u, t); nothing)
end

function run_update!(r::BlockRunner)
    r.every != 0 && r.due[] && r.gate.active || return nothing
    update!(r.znext, r.block, r.x, r.z, r.u, r.clock[])
    copyto!(r.z, r.znext)
    return nothing
end

# Where a port's signal is stored.
struct SignalSlot
    range::UnitRange{Int}
    size::Dims
end

# A model prepared for simulation: docs/design/001-engine.md, section 3.
struct CompiledModel
    runners::Vector{BlockRunner}      # in execution order
    signals::Vector{Float64}          # every block output
    x::Vector{Float64}                # continuous states of all blocks
    dx::Vector{Float64}
    clock::Base.RefValue{Float64}
    slots::Dict{String, SignalSlot}    # "block.port" => storage
    switch_times::Vector{Float64}     # sorted
    base::Rational{Int}               # seconds per tick
    multiples::Vector{Int}            # the different sample periods, in ticks
    on::Vector{Bool}                  # conditions of all blocks, as last evaluated
    was_on::Vector{Bool}              # the same, after the last event
    watchers::Vector{Tuple{BlockRunner, UnitRange{Int}}}   # blocks with conditions
    largest_step::Float64
    names::Vector{String}             # of the block of each runner
    owner::Vector{Int}                # the runner that computes each signal
    kept::Vector{Float64}             # all signals as last recorded
    controls::Vector{BlockRunner}     # those of the gates, outer ones first
    usual_mode::Symbol                # see `BlockRunner`
end

# `form` is applied to every block: `linear_form` when trimming or linearising.
function compile(m::Model; form = identity)
    check_model(m)
    m, aliases = flatten(m)
    if form !== identity
        m = copy(m)
        map!(form, m.blocks, m.blocks)
    end
    periods = unique(sample_time(b).period for b in m.blocks if sample_time(b) isa Periodic)
    base, multiples = common_ticks(periods)

    # Assign storage for outputs and states, in the order blocks were added.
    output_slots = Dict{PortIndex, SignalSlot}()
    signal_count = 0
    for (i, b) in enumerate(m.blocks), (j, p) in enumerate(outports(b))

        output_slots[(i, j)] = SignalSlot(signal_count .+ (1:prod(p.size)), p.size)
        signal_count += prod(p.size)
    end
    signals = zeros(signal_count)

    x = Float64[]
    state_ranges = map(m.blocks) do b
        first_state = length(x) + 1
        append!(x, initial_continuous(b))
        first_state:length(x)
    end
    dx = zero(x)
    on = Bool[]
    condition_ranges = map(m.blocks) do b
        first_condition = length(on) + 1
        append!(on, fill(false, condition_count(b)))
        first_condition:length(on)
    end
    clock = Ref(0.0)

    runners = BlockRunner[]
    watchers = Tuple{BlockRunner, UnitRange{Int}}[]
    order, owner = sorted_blocks(m), zeros(Int, signal_count)
    kept, always = zero(signals), always_on()
    for i in order
        b, range = m.blocks[i], state_ranges[i]
        y = ntuple(j -> port_view(signals, output_slots[(i, j)]), length(outports(b)))
        u = ntuple(j -> port_view(signals, output_slots[m.sources[(i, j)]]), length(inports(b)))
        rate, z = sample_time(b), copy(initial_discrete(b))
        every = rate isa Periodic ? multiples[findfirst(==(rate.period), periods)] :
                rate isa Triggered ? -1 : 0
        gate = haskey(m.gates, i) ? m.blocks[m.gates[i]].gate : always
        ranges = [output_slots[(i, j)].range for j in eachindex(outports(b))]
        push!(runners,
            BlockRunner(b, y, view(dx, range), view(x, range),
                z, copy(z), u, clock, every,
                view(on, condition_ranges[i]), Ref(every <= 0), signals, SignalChange[], gate,
                isempty(ranges) ? (1:0) : first(ranges[1]):last(ranges[end]), kept, Ref(true), Ref(false)))
        gate === always || push!(gate.members, runners[end])
        foreach(j -> owner[output_slots[(i, j)].range] .= length(runners), eachindex(outports(b)))
        isempty(condition_ranges[i]) || push!(watchers, (runners[end], condition_ranges[i]))
    end

    # An input is stored where its source is. If a block has an input and an
    # output of the same name, the output takes the name.
    slots = Dict{String, SignalSlot}()
    for (i, b) in enumerate(m.blocks)
        for (j, p) in enumerate(inports(b))
            slots["$(m.names[i]).$(p.name)"] = output_slots[m.sources[(i, j)]]
        end
        for (j, p) in enumerate(outports(b))
            slots["$(m.names[i]).$(p.name)"] = output_slots[(i, j)]
        end
    end

    for (name, source) in aliases
        slots[name] = output_slots[source]
    end

    times = Float64[t for b in m.blocks for t in switch_times(b)]
    return CompiledModel(
        runners, signals, x, dx, clock, slots, sort!(unique!(times)), base, multiples,
        on, copy(on), watchers, minimum(largest_step, m.blocks; init = Inf),
        m.names[order], owner, kept, filter(r -> r.block isa GateControl, runners),
        form === identity ? :step : :follow)
end

port_view(signals, slot::SignalSlot) = port_view(signals, slot.range, slot.size)
port_view(signals, range, ::Tuple{}) = view(signals, first(range))
port_view(signals, range, ::Dims{1}) = view(signals, range)
port_view(signals, range, size::Dims{2}) = reshape(view(signals, range), size)

function evaluate_outputs!(c::CompiledModel, x, t, mode = c.usual_mode)
    copyto!(c.x, x)
    c.clock[] = t
    for r in c.runners
        run_outputs!(r, mode)
    end
    return nothing
end

# With `trying`, `x` is only a guess inside a step, made before any event is handled.
function evaluate_derivatives!(dx, c::CompiledModel, x, t; trying = false)
    evaluate_outputs!(c, x, t)
    if trying
        for (r, range) in c.watchers
            run_trial!(r, view(c.was_on, range))
        end
    end
    fill!(c.dx, 0)
    foreach(run_derivatives!, c.runners)
    copyto!(dx, c.dx)
    return nothing
end

# Let blocks set their states from the first inputs. Needs all sampled blocks to be due.
function start_states!(c::CompiledModel, t)
    foreach(r -> r.block.gate.stopped = t, c.controls)
    evaluate_outputs!(c, copy(c.x), t, :decide)
end

# Remember the signals, so that a subsystem that stops can keep the last ones.
function keep_signals!(c::CompiledModel)
    (isempty(c.controls) || copyto!(c.kept, c.signals); nothing)
end

# Called when all is done at a moment when a gate may have changed. A triggered subsystem
# ran just for this moment, so its blocks now get their next state, and it stops.
function finish_moment!(c::CompiledModel)
    any(r -> is_triggered(r.block.gate), c.controls) || return
    foreach(r -> r.every < 0 && run_update!(r), c.runners)
    for r in c.controls
        g = r.block.gate
        r.gate.active && ((g.before, g.first) = (r.u[1][] > 0, false))
    end
    for r in c.controls
        g = r.block.gate
        is_triggered(g) && (g.on = false)
        was_active, g.active = g.active, r.gate.active && g.on
        was_active && !g.active && (g.stopped = c.clock[])
    end
end

# Change the elements of a signal from the next evaluation on. Returns the changes.
function change_signal!(c::CompiledModel, slot::SignalSlot, values; replace)
    return map(slot.range, values) do i, value
        change = SignalChange(i, value, replace, 0.0)
        push!(c.runners[c.owner[i]].changes, change)
        change
    end
end

function find_signal(c::CompiledModel, name)
    key = signal_key(c.slots, name)
    key === nothing && throw(ArgumentError(
        "no signal named `$name`; the model has $(quoted_list(sort!(collect(keys(c.slots)))))"))
    return c.slots[key]
end

# Evaluate the model and all conditions. Returns whether any has changed.
function conditions_changed!(c::CompiledModel, x, t, mode = c.usual_mode)
    evaluate_outputs!(c, x, t, mode)
    return current_conditions(c, mode) != c.was_on
end

# All conditions, now. The model must have been evaluated.
function current_conditions(c::CompiledModel, mode = c.usual_mode)
    for (r, range) in c.watchers
        run_conditions!(r, view(c.was_on, range), mode)
    end
    return c.on
end

# Tell blocks about conditions that changed. Returns whether any did.
function run_events!(c::CompiledModel)
    for (r, range) in c.watchers, (k, i) in enumerate(range)

        c.on[i] == c.was_on[i] || run_event!(r, k)
    end
    changed = c.on != c.was_on
    copyto!(c.was_on, c.on)
    return changed
end

# Choose which sampled blocks run at this tick, or none of them for `nothing`.
function set_due!(c::CompiledModel, tick)
    for r in c.runners
        r.every > 0 && (r.due[] = tick !== nothing && tick % r.every == 0)
    end
end

# Give all due blocks their next state. They read only signals and their own state,
# neither of which changes here, so the order of blocks does not matter.
update_states!(c::CompiledModel) = foreach(r -> r.every > 0 && run_update!(r), c.runners)
