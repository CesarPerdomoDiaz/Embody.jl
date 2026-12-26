# Position of a port: block number, then port number among its inputs or outputs.
const PortIndex = Tuple{Int, Int}

# How the editor shows a model; see `drawing.jl`. A new one is made for every change.
struct Drawing
    document::Dict{String, Any}         # as in a model file
    known::Dict{String, Any}            # `document(model)` at that time
    path::Union{Nothing, String}        # the file the model was read from or saved to
    text::Union{Nothing, String}        # what was in that file
    number::Int
end

"""
    Model(name)

A block diagram. Fill it with [`add!`](@ref) and [`connect!`](@ref), then use
[`check_model`](@ref) to confirm it is complete.

```julia
m = Model("example")
add!(m, "source", Constant(3))
add!(m, "speed", Integrator())
connect!(m, "source.out" => "speed.in")
check_model(m)
```

Use [`open_editor`](@ref)`(m)` to see it as a diagram.
"""
mutable struct Model
    name::String
    names::Vector{String}               # in the order the blocks were added
    blocks::Vector{AbstractBlock}
    numbers::Dict{String, Int}           # block name => block number
    sources::Dict{PortIndex, PortIndex}  # input => the output that drives it
    points::Vector{LinearPoint}         # marked for `linearise`
    # In a flat model: a block inside an enabled or triggered subsystem => its `GateControl`.
    gates::Dict{Int, Int}
    signals::Dict{PortIndex, String}     # output => the name given to its signal
    drawing::Union{Nothing, Drawing}
end

function Model(name::AbstractString)
    Model(name, String[], AbstractBlock[], Dict{String, Int}(),
        Dict{PortIndex, PortIndex}(), LinearPoint[], Dict{Int, Int}(),
        Dict{PortIndex, String}(), nothing)
end

function Base.copy(m::Model)
    Model(m.name, copy(m.names), copy(m.blocks), copy(m.numbers),
        copy(m.sources), copy(m.points), copy(m.gates), copy(m.signals),
        # A copy looks the same, but does not belong to the file.
        m.drawing === nothing ? nothing : Drawing(m.drawing.document, m.drawing.known))
end

"""
    setlinio!(model, points)

Mark signals of `model` as linear analysis points, replacing earlier ones. `points` is a
[`linio`](@ref) or a list of them. They are saved with the model, and `linearise` uses them.
"""
function setlinio!(m::Model, points)
    points = points isa LinearPoint ? [points] : collect(LinearPoint, points)
    copyto!(resize!(m.points, length(points)), points)
    return m
end

"The linear analysis points marked in a model, as a list to change or to pass to `linearise`."
getlinio(m::Model) = copy(m.points)

function Base.show(io::IO, m::Model)
    print(io, "Model(", repr(m.name), ") with ",
        length(m.blocks), " block(s) and ", length(m.sources), " connection(s)")
end
function Base.show(io::IO, ::MIME"text/plain", m::Model)
    title = "Model \"$(m.name)\": $(counted(length(m.blocks), "block")), " *
            counted(length(m.sources), "connection")
    function wires(i, b)
        join(
            (haskey(m.sources, (i, j)) ? output_name(m, m.sources[(i, j)]) :
             "(not connected)" for j in eachindex(inports(b))),
            ", ")
    end
    rows = [[m.names[i], string(nameof(typeof(b))), wires(i, b)]
            for (i, b) in enumerate(m.blocks)]
    print_lines(
        io, [title; "";
             table_lines(["Block", "Type", "Inputs from"], rows; most = most_rows(io))])
end

"""
    add!(model, name, block)

Add `block` under a unique `name` and return the model. Names follow the rules
for Julia variable names, so they cannot contain spaces, `.` or `/`.
"""
function add!(m::Model, name::AbstractString, block::AbstractBlock)
    Base.isidentifier(name) || throw(ArgumentError(
        "invalid block name $(repr(name)): use letters, digits and `_`, not starting with a digit"))
    haskey(m.numbers, name) && throw(ArgumentError(
        "the model already has a block named `$name`"))
    check_structure(block)
    push!(m.names, name)
    push!(m.blocks, block)
    m.numbers[name] = length(m.blocks)
    return m
end

function add!(m::Model, name::AbstractString, inner::Model; options...)
    add!(m, name, Subsystem(copy(inner); options...))
end

"""
    connect!(model, "block.port" => "block.port")

Connect an output to an input and return the model. An output can drive many
inputs, but each input has exactly one source. Sizes must match, and so must
units, frames and bus signals where both ports declare them.

If the connection is invalid, an `ArgumentError` is thrown and the model is unchanged.
"""
function connect!(m::Model, connection::Pair{<:AbstractString, <:AbstractString})
    from, to = connection
    source, out = find_port(m, from, outports, "output", inports, "input")
    target, in = find_port(m, to, inports, "input", outports, "output")
    problem(msg) = throw(ArgumentError("cannot connect `$from` to `$to`: $msg"))

    if haskey(m.sources, target)
        problem("`$to` is already driven by `$(output_name(m, m.sources[target]))`")
    end
    out.size == in.size ||
        problem("sizes differ, $(describe_size(out.size)) and $(describe_size(in.size))")
    for (what, a, b) in (("units", out.unit, in.unit), ("frames", out.frame, in.frame),
        ("bus signals", out.bus, in.bus))
        isempty(a) || isempty(b) || a == b || problem("$what differ, `$a` and `$b`")
    end

    m.sources[target] = source
    return m
end

"""
    check_model(model)

Return `true` if every input is connected and there is no algebraic loop.
Otherwise throw an `ArgumentError` listing all the unconnected inputs, `From` blocks without a `Goto`, or naming
the blocks in a loop, or those that cannot be in a triggered subsystem.
"""
function check_model(m::Model)
    missing_inputs = ["$prefix$(level.names[i]).$(inports(level.blocks[i])[j].name)"
                      for (level, prefix) in all_levels(m)
                      for (i, j) in unconnected_inputs(level)]
    isempty(missing_inputs) || throw(ArgumentError(
        "model $(repr(m.name)) has unconnected inputs: $(quoted_list(missing_inputs; limit = typemax(Int)))"))
    tags = tag_problems(m)
    isempty(tags) ||
        throw(ArgumentError(join(("block `$name`: $reason" for (name, reason) in tags), "\n")))
    flat, _ = flatten(m)
    misplaced = misplaced_blocks(flat)
    isempty(misplaced) || throw(ArgumentError(join(
        ("block `$name`: $reason"
        for (name, reason) in misplaced), "\n")))
    sorted_blocks(flat)
    return true
end

# The model and every subsystem in it, each with the start of its blocks' full names.
function all_levels(m::Model, prefix = "")
    found = Tuple{Model, String}[(m, prefix)]
    for (name, b) in zip(m.names, m.blocks)
        b isa Subsystem && append!(found, all_levels(b.model, "$prefix$name/"))
    end
    return found
end

function unconnected_inputs(m::Model)
    PortIndex[(i, j) for (i, b) in enumerate(m.blocks)
              for j in eachindex(inports(b)) if !haskey(m.sources, (i, j))]
end

"""
    name_signal!(model, "block.port", name)

Give the signal of a connected output a name, such as `"pitch rate"`, or take it away with `""`. It
is saved with the model, shown on the wire in the editor and on scopes, and finds the signal
in a result: `result["pitch rate"]`. If a block has the same name, the signal is meant.

A signal inside a subsystem is found with the subsystem's name before it, as in
`result["controller/error"]`.
"""
function name_signal!(m::Model, signal::AbstractString, name::AbstractString)
    output, _ = find_port(m, signal, outports, "output", inports, "input")
    name = String(strip(name))
    isempty(name) && (delete!(m.signals, output); return m)
    occursin(r"[./,\[\]\"\p{Cc}]", name) && throw(ArgumentError(
        "invalid signal name $(repr(name)): it cannot contain any of . / , [ ] and \""))
    any(==(output), values(m.sources)) ||
        throw(ArgumentError("cannot name `$signal`: connect it first"))
    for (other, taken) in m.signals
        taken == name && other != output &&
            throw(ArgumentError(
                "`$name` is already the name of the signal from `$(output_name(m, other))`"))
    end
    m.signals[output] = name
    return m
end

# The names given to signals, also in subsystems, with the outputs they are from.
function named_signals(m::Model)
    Dict{String, String}(prefix * name => prefix * output_name(level, output)
    for (level, prefix) in all_levels(m) for (output, name) in level.signals)
end

# Look up "block.port". The `other` arguments are the opposite direction, used
# only to explain a connection made the wrong way round.
function find_port(m::Model, path, ports, kind, other_ports, other_kind)
    parts = split(path, '.')
    length(parts) == 2 && !any(isempty, parts) || throw(ArgumentError(
        "invalid port $(repr(path)): write it as \"block.port\""))
    name, port = parts

    haskey(m.numbers, name) || throw(ArgumentError("the model has no block named `$name`" *
                        (isempty(m.names) ? "" : "; it has $(quoted_list(m.names))")))
    i = m.numbers[name]
    available = ports(m.blocks[i])
    j = findfirst(p -> p.name == Symbol(port), available)
    if j === nothing
        if any(p -> p.name == Symbol(port), other_ports(m.blocks[i]))
            throw(ArgumentError("`$path` is an $other_kind, but an $kind is needed here; " *
                                "connections are written output => input"))
        end
        names = [string(p.name) for p in available]
        throw(ArgumentError("block `$name` has no $kind named `$port`; " *
                            (isempty(names) ? "it has no $(kind)s" :
                             "it has $(quoted_list(names))")))
    end
    return (i, j), available[j]
end

output_name(m::Model, (i, j)::PortIndex) = "$(m.names[i]).$(outports(m.blocks[i])[j].name)"

function quoted_list(names; limit = 10)
    text = join(("`$n`" for n in Iterators.take(names, limit)), ", ")
    extra = length(names) - limit
    return extra > 0 ? "$text and $extra more" : text
end
