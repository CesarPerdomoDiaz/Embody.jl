# Replace subsystems by their contents, and tags by wires, so that the engine sees only plain blocks:
# docs/design/001-engine.md, section 3.

# One diagram within a model. `flat` gives each block's number in the flat model, or 0
# for a subsystem, one of its port blocks, or a `Goto` or `From`. Those of the top diagram are plain blocks, and
# so are the outputs of a subsystem that does not always run, a global `Goto` among them.
struct Level
    model::Model
    prefix::String
    parent::Union{Nothing, Level}
    number::Int                     # of this subsystem in the parent
    flat::Vector{Int}
    children::Dict{Int, Level}
    gate::Int                       # the `GateControl` of its blocks in the flat model, or 0
end

"""
Returns a model without subsystems or tags, and a dictionary from the names of ports that no
longer exist, such as `controller.command`, to the output that drives them.
"""
function flatten(m::Model)
    any(b -> b isa Union{Subsystem, Goto, From}, m.blocks) ||
        return m, Dict{String, PortIndex}()
    flat = Model(m.name)
    levels = Level[]
    top = add_level!(flat, levels, m, "", nothing, 0, 0)

    aliases = Dict{String, PortIndex}()
    for level in levels, (i, b) in enumerate(level.model.blocks)

        name = level.prefix * level.model.names[i]
        for (j, p) in enumerate(inports(b))
            source = find_source(level, i, j)
            source === nothing && continue
            level.flat[i] == 0 ? (aliases["$name.$(p.name)"] = source) :
            (flat.sources[(level.flat[i], j)] = source)
        end
        if b isa Subsystem && level.children[i].gate != level.gate
            source = find_source(level, i, length(inports(b)))
            source === nothing || (flat.sources[(level.children[i].gate, 1)] = source)
        end
        level.flat[i] == 0 || continue
        for (j, p) in enumerate(outports(b))
            source = find_output(level, (i, j))
            source === nothing || (aliases["$name.$(p.name)"] = source)
        end
    end
    return flat, aliases
end

function add_level!(flat, levels, m, prefix, parent, number, gate)
    level = Level(
        m, prefix, parent, number, zeros(Int, length(m.blocks)), Dict{Int, Level}(), gate)
    function place!(name, b)
        push!(flat.names, name)
        push!(flat.blocks, b)
        gate == 0 || (flat.gates[length(flat.blocks)] = gate)
        return flat.numbers[name] = length(flat.blocks)
    end
    owner = parent === nothing ? nothing : parent.model.blocks[number]
    push!(levels, level)
    for (i, b) in enumerate(m.blocks)
        name = prefix * m.names[i]
        if b isa Subsystem
            inner_gate = b.runs == "always" ? gate :
                         place!(name, GateControl(Gate(Symbol(b.runs), b.states ==
                                                                       "reset")))
            level.children[i] = add_level!(
                flat, levels, b.model, name * "/", level, i, inner_gate)
        elseif b isa Goto
            if b.scope == "global" && gate != 0
                level.flat[i] = place!(name, GateOutput(b.size, resets_outputs(level)))
            end
        elseif b isa From
            continue
        elseif parent === nothing || !(b isa Union{Inport, Outport})
            level.flat[i] = place!(name, b)
        elseif b isa Outport && owner.runs != "always"
            level.flat[i] = place!(name, GateOutput(b.size, resets_outputs(level)))
        end
    end
    return level
end

# Whether outputs become 0 while the innermost subsystem that can be off is off.
function resets_outputs(level::Level)
    owner = level.parent.model.blocks[level.number]
    return owner.runs == "always" ? resets_outputs(level.parent) :
           owner.runs == "enabled" && owner.outputs == "reset"
end

# The output of a plain block that drives an input, or `nothing` if there is none.
function find_source(level::Level, i, j, steps = 0)
    haskey(level.model.sources, (i, j)) ?
    find_output(level, level.model.sources[(i, j)], steps) : nothing
end

function find_output(level::Level, (i, j)::PortIndex, steps = 0)
    steps > 10_000 && throw(ArgumentError(
        "algebraic loop: a wire through " *
        (isempty(level.prefix) ? "Goto and From blocks" :
         "subsystem `$(chopsuffix(level.prefix, "/"))`") * " leads back to itself"))
    b = level.model.blocks[i]
    if b isa Subsystem
        inside, port = level.children[i], inner_ports(b, Outport)[j]
        return inside.flat[port] == 0 ? find_source(inside, port, 1, steps + 1) :
               (inside.flat[port], 1)
    elseif b isa Inport && level.parent !== nothing
        k = findfirst(==(i), inner_ports(level.parent.model.blocks[level.number], Inport))
        return find_source(level.parent, level.number, k, steps + 1)
    elseif b isa From
        found = gotos(level, b.tag)
        isempty(found) && return nothing
        place, k = first(found)
        return place.flat[k] == 0 ? find_source(place, k, 1, steps + 1) : (place.flat[k], 1)
    end
    return (level.flat[i], j)
end

# ---- Tags ----

is_goto(b, tag) = b isa Goto && b.tag == tag

# The `Goto` blocks that a `From` with this tag in `level` reads, as (level, number): those of its own
# diagram, or else the global ones. In a correct model there is one.
function gotos(level::Level, tag)
    found = [(level, k) for (k, b) in enumerate(level.model.blocks) if is_goto(b, tag)]
    return isempty(found) ? global_gotos(level, tag) : found
end

function global_gotos(level::Level, tag)
    [(place, k) for place in levels_of_file(level)
     for (k, b) in enumerate(place.model.blocks) if is_goto(b, tag) && b.scope == "global"]
end

function from_file(level::Level)
    level.parent !== nothing && !isempty(level.parent.model.blocks[level.number].file)
end

# All the diagrams kept in the same file as this one.
function levels_of_file(level::Level)
    while level.parent !== nothing && !from_file(level)
        level = level.parent
    end
    found = [level]
    for place in found, i in sort!(collect(keys(place.children)))      # `found` grows meanwhile

        from_file(place.children[i]) || push!(found, place.children[i])
    end
    return found
end

"What is wrong with the `Goto` and `From` blocks of a model, as pairs of a block's full name and a reason."
function tag_problems(m::Model)
    levels, problems = Level[], Tuple{String, String}[]
    any(level -> any(b -> b isa Union{Goto, From}, level.blocks), first.(all_levels(m))) ||
        return problems
    add_level!(Model(m.name), levels, m, "", nothing, 0, 0)
    full((level, k)) = level.prefix * level.model.names[k]
    for level in levels, (i, b) in enumerate(level.model.blocks)

        report(reason) = push!(problems, (full((level, i)), reason))
        if b isa Goto
            rivals = [(level, k)
                      for (k, other) in enumerate(level.model.blocks)
                      if is_goto(other, b.tag)]
            b.scope == "global" && append!(rivals, global_gotos(level, b.tag))
            rivals = unique(full(r) for r in rivals if full(r) != full((level, i)))
            isempty(rivals) ||
                report("the tag `$(b.tag)` is also used by $(quoted_list(rivals)); each Goto needs a tag of its own")
        elseif b isa From
            found = gotos(level, b.tag)
            if isempty(found)
                hidden = [full((place, k)) for place in levels_of_file(level)
                          for (k, other) in enumerate(place.model.blocks)
                          if is_goto(other, b.tag)]
                report("no Goto block has the tag `$(b.tag)`" * (isempty(hidden) ? "" :
                        " in this diagram; to use $(quoted_list(hidden)) from here, set its scope to global"))
            else
                place, k = first(found)
                size = place.model.blocks[k].size
                size == b.size ||
                    report("its size is $(describe_size(b.size)), but the signal of `$(full((place, k)))` is $(describe_size(size))")
            end
        end
    end
    return problems
end
