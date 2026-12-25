# One block with views of everything it reads and writes. Keeping the views and
# the clock here lets a block run without allocating memory.
struct BlockRunner{B<:AbstractBlock,Y,X,Z,U,C}
    block::B
    y::Y
    dx::X
    x::X
    z::Z
    znext::Z
    u::U
    clock::Base.RefValue{Float64}
    every::Int                      # ticks between samples, or 0 for a continuous block
    on::C                           # its conditions now
    due::Base.RefValue{Bool}        # whether to run now; always true for a continuous block
end

# A sampled block that is not due keeps its last outputs, which stay in storage.
run_outputs!(r::BlockRunner) =
    (r.due[] && outputs!(r.y, r.block, r.x, r.z, r.u, r.clock[]); nothing)
run_derivatives!(r::BlockRunner) =
    (derivatives!(r.dx, r.block, r.x, r.z, r.u, r.clock[]); nothing)

run_conditions!(r::BlockRunner) =
    (conditions!(r.on, r.block, r.x, r.z, r.u, r.clock[]); nothing)
run_event!(r::BlockRunner, k) =
    (event!(r.x, r.block, k, r.on[k], r.z, r.u, r.clock[]); nothing)
run_accept!(r::BlockRunner, t) =
    (r.every == 0 && accept!(r.z, r.block, r.x, r.u, t); nothing)
run_start!(r::BlockRunner) = (start!(r.x, r.z, r.block, r.u, r.clock[]); nothing)

function run_update!(r::BlockRunner)
    r.every > 0 && r.due[] || return nothing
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
    slots::Dict{String,SignalSlot}    # "block.port" => storage
    switch_times::Vector{Float64}     # sorted
    base::Rational{Int}               # seconds per tick
    multiples::Vector{Int}            # the different sample periods, in ticks
    on::Vector{Bool}                  # conditions of all blocks, as last evaluated
    was_on::Vector{Bool}              # the same, after the last event
    watchers::Vector{Tuple{BlockRunner,UnitRange{Int}}}   # blocks with conditions
    largest_step::Float64
end

function compile(m::Model)
    check_model(m)
    m, aliases = flatten(m)
    periods = unique(sample_time(b).period for b in m.blocks if sample_time(b) isa Periodic)
    base, multiples = common_ticks(periods)

    # Assign storage for outputs and states, in the order blocks were added.
    output_slots = Dict{PortIndex,SignalSlot}()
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
    watchers = Tuple{BlockRunner,UnitRange{Int}}[]
    for i in sorted_blocks(m)
        b, range = m.blocks[i], state_ranges[i]
        y = ntuple(j -> port_view(signals, output_slots[(i, j)]), length(outports(b)))
        u = ntuple(j -> port_view(signals, output_slots[m.sources[(i, j)]]), length(inports(b)))
        rate, z = sample_time(b), copy(initial_discrete(b))
        every = rate isa Periodic ? multiples[findfirst(==(rate.period), periods)] : 0
        push!(runners, BlockRunner(b, y, view(dx, range), view(x, range),
            z, copy(z), u, clock, every,
            view(on, condition_ranges[i]), Ref(every == 0)))
        isempty(condition_ranges[i]) || push!(watchers, (runners[end], condition_ranges[i]))
    end

    # An input is stored where its source is. If a block has an input and an
    # output of the same name, the output takes the name.
    slots = Dict{String,SignalSlot}()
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
    return CompiledModel(runners, signals, x, dx, clock, slots, sort!(unique!(times)), base, multiples,
        on, copy(on), watchers, minimum(largest_step, m.blocks; init = Inf))
end

port_view(signals, slot::SignalSlot) = port_view(signals, slot.range, slot.size)
port_view(signals, range, ::Tuple{}) = view(signals, first(range))
port_view(signals, range, ::Dims{1}) = view(signals, range)
port_view(signals, range, size::Dims{2}) = reshape(view(signals, range), size)

function evaluate_outputs!(c::CompiledModel, x, t)
    copyto!(c.x, x)
    c.clock[] = t
    foreach(run_outputs!, c.runners)
    return nothing
end

function evaluate_derivatives!(dx, c::CompiledModel, x, t)
    evaluate_outputs!(c, x, t)
    fill!(c.dx, 0)
    foreach(run_derivatives!, c.runners)
    copyto!(dx, c.dx)
    return nothing
end

# Let blocks set their states from the first inputs. Needs all sampled blocks to be due.
function start_states!(c::CompiledModel, t)
    c.clock[] = t
    for r in c.runners
        run_outputs!(r)
        run_start!(r)
        run_outputs!(r)
    end
end

# Evaluate the model and all conditions. Returns whether any has changed.
function conditions_changed!(c::CompiledModel, x, t)
    evaluate_outputs!(c, x, t)
    for (r, _) in c.watchers
        run_conditions!(r)
    end
    return c.on != c.was_on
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
update_states!(c::CompiledModel) = foreach(run_update!, c.runners)
