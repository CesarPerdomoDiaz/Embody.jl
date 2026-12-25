# One block with views of everything it reads and writes. Keeping the views and
# the clock here lets a block run without allocating memory.
struct BlockRunner{B<:AbstractBlock,Y,X,Z,U}
    block::B
    y::Y
    dx::X
    x::X
    z::Z
    u::U
    clock::Base.RefValue{Float64}
end

run_outputs!(r::BlockRunner) = (outputs!(r.y, r.block, r.x, r.z, r.u, r.clock[]); nothing)
run_derivatives!(r::BlockRunner) =
    (derivatives!(r.dx, r.block, r.x, r.z, r.u, r.clock[]); nothing)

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
end

function compile(m::Model)
    check_model(m)
    for (name, b) in zip(m.names, m.blocks)
        sample_time(b) isa Continuous || throw(ArgumentError(
            "block `$name` is periodic; sampled blocks cannot be simulated yet"))
    end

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
    clock = Ref(0.0)

    runners = BlockRunner[]
    for i in sorted_blocks(m)
        b, range = m.blocks[i], state_ranges[i]
        y = ntuple(j -> port_view(signals, output_slots[(i, j)]), length(outports(b)))
        u = ntuple(j -> port_view(signals, output_slots[m.sources[(i, j)]]), length(inports(b)))
        push!(runners, BlockRunner(b, y, view(dx, range), view(x, range),
            initial_discrete(b), u, clock))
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

    times = Float64[t for b in m.blocks for t in switch_times(b)]
    return CompiledModel(runners, signals, x, dx, clock, slots, sort!(unique!(times)))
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
