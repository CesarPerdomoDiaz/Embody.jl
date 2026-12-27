# Stopping a run and going on later: docs/design/004-live.md.

# Everything one block remembers. `gate` is for the block that controls an enabled or triggered subsystem.
struct BlockState
    x::Vector{Float64}
    z::Vector{Float64}
    y::Vector{Float64}              # its outputs, which a sampled block holds
    kept::Vector{Float64}
    on::Vector{Bool}                # its conditions
    flags::Vector{Bool}             # `starting` and `fresh`
    gate::Vector{Float64}           # on, active, first, before, stopped
    changes::Vector{Vector{Float64}}    # element, value and whether it replaces the output
end
const STATE_PARTS = fieldnames(BlockState)

"""
    SimulationState

Everything a run needs to go on later exactly where it stopped. Every [`SimulationResult`](@ref) of
[`simulate`](@ref) has the state at its end, from [`final_state`](@ref).
"""
struct SimulationState
    time::Float64
    origin::Float64                 # when the first run began, from which sample times are counted
    blocks::Dict{String, BlockState}
end
Base.show(io::IO, s::SimulationState) = print(io, "SimulationState(", s.time, " s)")
function Base.show(io::IO, ::MIME"text/plain", s::SimulationState)
    print(io, "Simulation state at $(neat(s.time)) s, of $(counted(length(s.blocks), "block"))")
end

"""
    final_state(result)

The [`SimulationState`](@ref) at the end of a run. Go on from there with `simulate(m; from = state, stop = 20)`, or
keep it for another day with [`save_state`](@ref).
"""
function final_state(r::SimulationResult)
    r.final === nothing &&
        throw(ArgumentError("this result has no final state; only one from `simulate` does"))
    return r.final
end

function capture_state(c::CompiledModel, time, origin)
    conditions = Dict(objectid(r.on) => c.was_on[range] for (r, range) in c.watchers)
    blocks = map(c.names, c.runners) do name, r
        g = r.block isa GateControl ? r.block.gate : nothing
        name => BlockState(copy(r.x), copy(r.z), c.signals[r.range], c.kept[r.range],
            get(conditions, objectid(r.on), Bool[]), [r.starting[], r.fresh[]],
            g === nothing ? Float64[] :
            Float64[g.on, g.active, g.first, g.before, g.stopped],
            [[change.index - first(r.range) + 1, change.value, change.replace]
             for change in r.changes])
    end
    return SimulationState(time, origin, Dict(blocks))
end

# Blocks can have other settings than before, but the same ones must be there. New inputs, in the
# blocks `except`, take the place of what those had.
function restore_run_state!(c::CompiledModel, s::SimulationState; except = String[])
    changed(name) = throw(ArgumentError(
        "the saved state does not fit block `$name`; blocks can have new settings, but the model must have the same blocks"))
    for name in keys(s.blocks)
        name in c.names || changed(name)
    end
    ranges = Dict(objectid(r.on) => range for (r, range) in c.watchers)
    for (name, r) in zip(c.names, c.runners)
        b = get(s.blocks, name, nothing)
        b === nothing && changed(name)
        conditions = get(ranges, objectid(r.on), 1:0)
        # An Inport driven by data has more to remember than one that is not.
        name in except && isempty(r.x) && continue
        length(b.x) == length(r.x) && length(b.y) == length(b.kept) == length(r.range) &&
        length(b.on) == length(conditions) &&
        isempty(b.gate) == !(r.block isa GateControl) ||
            changed(name)
        copyto!(r.x, b.x)
        # Some blocks remember more as time goes on.
        length(b.z) == length(r.z) ||
            (resize!(r.z, length(b.z)); resize!(r.znext, length(b.z)))
        copyto!(r.z, b.z)
        c.signals[r.range], c.kept[r.range] = b.y, b.kept
        c.was_on[conditions] = c.on[conditions] = b.on
        r.starting[], r.fresh[] = b.flags
        if r.block isa GateControl
            g = r.block.gate
            g.on, g.active, g.first, g.before = b.gate[1:4] .!= 0
            g.stopped = b.gate[5]
        end
        for (element, value, replace) in b.changes
            push!(r.changes, SignalChange(
                first(r.range) + Int(element) - 1, value, replace !=
                                                          0, 0.0))
        end
    end
    return nothing
end

"""
    save_state(path, result)
    save_state(path, state)

Write where a run stopped to a TOML file, to go on from there another day with [`load_state`](@ref).
"""
function save_state(path::AbstractString, s::SimulationState)
    blocks = Dict{String, Any}(name => Dict{String, Any}(string(part) => getfield(b, part)
                               for part in STATE_PARTS if !isempty(getfield(b, part)))
    for (name, b) in s.blocks)
    open(path, "w") do io
        TOML.print(io,
            Dict("state_version" => 1, "time" => s.time, "origin" => s.origin, "blocks" =>
                blocks);
            sorted = true)
    end
    return nothing
end
save_state(path::AbstractString, r::SimulationResult) = save_state(path, final_state(r))

"""
    load_state(path)

Read a [`SimulationState`](@ref) written by [`save_state`](@ref):

```julia
save_state("cruise.toml", simulate(m; stop = 60))
out = simulate(m; from = load_state("cruise.toml"), stop = 120)
```
"""
function load_state(path::AbstractString)
    doc = TOML.tryparsefile(path)
    doc isa AbstractDict && get(doc, "state_version", nothing) == 1 ||
        throw(ArgumentError("$(repr(path)) is not a saved state of a simulation"))
    try
        blocks = Dict(name => BlockState((collect(eltype(type), get(b, string(part), []))
                      for (part, type) in zip(STATE_PARTS, fieldtypes(BlockState)))...)
        for (name, b) in doc["blocks"])
        return SimulationState(doc["time"], doc["origin"], blocks)
    catch e
        e isa Union{KeyError, MethodError, TypeError} || rethrow()
        throw(ArgumentError("$(repr(path)) is damaged"))
    end
end

"""
    vcat(result, later)

Join the result of a run and that of the run that went on from it.
"""
function Base.vcat(a::SimulationResult, b::SimulationResult)
    a.slots == b.slots || throw(ArgumentError("the results do not hold the same signals"))
    last(a.time) == first(b.time) ||
        throw(ArgumentError("the second run must begin at $(last(a.time)) s, where the first one ended"))
    return SimulationResult(
        [a.time; b.time[2:end]], [a.values b.values[:, 2:end]], a.slots, a.names, b.final)
end
