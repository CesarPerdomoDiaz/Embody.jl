# Replace subsystems by their contents, so that the engine sees only plain blocks:
# docs/design/001-engine.md, section 3.

# One diagram within a model. `flat` gives each block's number in the flat model, or 0
# for a subsystem or one of its port blocks. Those of the top diagram are plain blocks.
struct Level
    model::Model
    prefix::String
    parent::Union{Nothing,Level}
    number::Int                     # of this subsystem in the parent
    flat::Vector{Int}
    children::Dict{Int,Level}
end

"""
Returns a model without subsystems, and a dictionary from the names of ports that no
longer exist, such as `controller.command`, to the output that drives them.
"""
function flatten(m::Model)
    any(b -> b isa Subsystem, m.blocks) || return m, Dict{String,PortIndex}()
    flat = Model(m.name)
    levels = Level[]
    top = add_level!(flat, levels, m, "", nothing, 0)

    aliases = Dict{String,PortIndex}()
    for level in levels, (i, b) in enumerate(level.model.blocks)
        name = level.prefix * level.model.names[i]
        for (j, p) in enumerate(inports(b))
            source = find_source(level, i, j)
            source === nothing && continue
            level.flat[i] == 0 ? (aliases["$name.$(p.name)"] = source) : (flat.sources[(level.flat[i], j)] = source)
        end
        level.flat[i] == 0 || continue
        for (j, p) in enumerate(outports(b))
            source = find_output(level, (i, j))
            source === nothing || (aliases["$name.$(p.name)"] = source)
        end
    end
    return flat, aliases
end

function add_level!(flat, levels, m, prefix, parent, number)
    level = Level(m, prefix, parent, number, zeros(Int, length(m.blocks)), Dict{Int,Level}())
    push!(levels, level)
    for (i, b) in enumerate(m.blocks)
        name = prefix * m.names[i]
        if b isa Subsystem
            level.children[i] = add_level!(flat, levels, b.model, name * "/", level, i)
        elseif parent === nothing || !(b isa Union{Inport,Outport})
            push!(flat.names, name)
            push!(flat.blocks, b)
            flat.numbers[name] = length(flat.blocks)
            level.flat[i] = length(flat.blocks)
        end
    end
    return level
end

# The output of a plain block that drives an input, or `nothing` if there is none.
find_source(level::Level, i, j, steps = 0) =
    haskey(level.model.sources, (i, j)) ? find_output(level, level.model.sources[(i, j)], steps) : nothing

function find_output(level::Level, (i, j)::PortIndex, steps = 0)
    steps > 10_000 && throw(ArgumentError(
        "algebraic loop: a wire through subsystem `$(chopsuffix(level.prefix, "/"))` leads back to itself"))
    b = level.model.blocks[i]
    if b isa Subsystem
        return find_source(level.children[i], inner_ports(b, Outport)[j], 1, steps + 1)
    elseif b isa Inport && level.parent !== nothing
        k = findfirst(==(i), inner_ports(level.parent.model.blocks[level.number], Inport))
        return find_source(level.parent, level.number, k, steps + 1)
    end
    return (level.flat[i], j)
end
