# Model files: docs/design/001-engine.md, section 5.
#
# A "document" is a model as nested dictionaries and arrays, with the same layout
# whether it came from a TOML file or from the editor. Nothing in it is ever run.

const FORMAT_VERSION = 1

# Something wrong with a document. `block` and `connection` say where, if known;
# `connection` counts from 1, in the diagram named by `level`: "" for the top one, or
# the start of its blocks' full names, such as "controller/".
struct Problem
    message::String
    block::Union{Nothing, String}      # full name
    connection::Union{Nothing, Int}
    level::String
end

function Problem(message; block = nothing, connection = nothing, level = "")
    Problem(message, block === nothing ? nothing : level * block, connection, level)
end

message_of(e::ArgumentError) = e.msg
message_of(e) = sprint(showerror, e)

"""
    load_model(path, workspace = Main; variables...)

Read a model from a TOML file. A variable used by a block is looked for in this order:

1. keyword arguments, as in `load_model("motor.toml"; Kp = 3)`;
2. the variables stored in the file;
3. global variables of `workspace`, which is what you define at the Julia prompt.
   Use `nothing` to do without.

Values are read once, now. Load the model again after changing a variable. The same goes for
other files that the model uses, through a [`ModelReference`](@ref).

Loading never runs code from the file. Throws an `ArgumentError` listing
everything that is wrong with it. Unconnected inputs are allowed, since a file may
hold unfinished work; `simulate` reports those.
"""
function load_model(path::AbstractString, workspace::Union{Nothing, Module} = Main; variables...)
    text = read(path, String)
    doc = parse_document(text)
    model, problems = build_model(doc; place = place_of_file(path), variables, workspace)
    isempty(problems) || throw(ArgumentError(
        "cannot load $(repr(path)):" * join("\n  - " * describe(p) for p in problems)))
    return keep_drawing!(model, doc, path, text; variables)
end

"""
    save_model(path, model)

Write a model to a TOML file, replacing any file already there.

A model that was opened in the editor or loaded from a file keeps the positions of its blocks, its
variables, and settings that use a variable, such as `Kp`. A setting changed in Julia since then is
written as its value.
"""
function save_model(path::AbstractString, m::Model)
    doc = drawn_document(m; folder = dirname(abspath(path)))
    text = format_document(doc)
    write(path, text)
    current_drawing!(m)
    remember_file!(m, path, text)
    # Files that the model uses are now named from the folder of this one.
    isequal(m.drawing.document, doc) ||
        (m.drawing = with_document(m.drawing, doc, m.drawing.known))
    return nothing
end

describe(p::Problem) = p.block === nothing ? p.message : "block `$(p.block)`: $(p.message)"

read_document(path) = parse_document(read(path, String))

function parse_document(text::AbstractString)
    doc = TOML.tryparse(text)
    doc isa TOML.ParserError && throw(ArgumentError(
        "this is not a valid model file: $(sprint(showerror, doc))"))
    version = get(doc, "format_version", nothing)
    version isa Integer ||
        throw(ArgumentError("this is not a SimulationLink model: it has no `format_version`"))
    version <= FORMAT_VERSION || throw(ArgumentError(
        "this model uses file format $version, but this version of SimulationLink only reads up to " *
        "$FORMAT_VERSION; a newer version is needed"))
    return doc
end

# ---- Document to model ----

const Table = AbstractDict{String}

# Where files named in a model are looked for, and the files being read now, outermost first.
struct Place
    folder::String
    loading::Vector{String}
end
Place(folder::AbstractString = pwd()) = Place(folder, String[])
function place_of_file(path, outer = String[])
    Place(dirname(abspath(path)), [outer; isfile(path) ? realpath(path) : abspath(path)])
end

function build_file(path; options...)
    build_model(read_document(path); place = place_of_file(path), options...)
end

"Build a model as far as possible. Returns it with a list of everything wrong."
function build_model(doc::Table; variables = (;), workspace = nothing, place = Place())
    problems = Problem[]
    values = read_variables(doc, variables, problems)
    m = build_level(
        doc, get_text(doc, "name", "untitled"), "", values, workspace, place, problems)
    read_points!(m, doc, problems)
    return m, problems
end

function read_points!(m, doc, problems)
    # Without some block, its signals cannot be found, so do not complain about those too.
    complete = isempty(problems)
    signals = Dict("$prefix$name.$(p.name)" => true for (level, prefix) in all_levels(m)
    for (name, b) in zip(level.names, level.blocks)
    for p in (inports(b)..., outports(b)...))
    for entry in get_list(doc, "linear_points", problems)
        try
            entry isa Table &&
            all(key -> get(entry, key, nothing) isa AbstractString, ("signal", "type")) ||
                throw(ArgumentError("it needs a `signal` and a `type`"))
            complete && signal_key(signals, entry["signal"]) === nothing &&
                throw(ArgumentError("there is no signal `$(entry["signal"])`"))
            push!(m.points, LinearPoint(entry["signal"], entry["type"]))
        catch e
            e isa ArgumentError || rethrow()
            push!(problems, Problem("linear analysis point: $(e.msg)"))
        end
    end
end

# Build one diagram, adding what is wrong to `problems`.
function build_level(doc, title, level, values, workspace, place, problems)
    m = Model(title)
    for (k, entry) in enumerate(get_list(doc, "blocks", problems, level))
        name = entry isa Table ? get(entry, "name", nothing) : nothing
        if !(name isa AbstractString)
            push!(problems, Problem("block number $k has no name"; level))
            continue
        end
        try
            type = get(entry, "type", nothing)
            block = if type == "Subsystem"
                inner = build_level(
                    entry, name, "$level$name/", values, workspace, place, problems)
                runs, states, outputs = read_settings(entry, values, workspace; ignore = INNER_KEYS)
                Subsystem(inner; runs, states, outputs)
            elseif type == "ModelReference"
                build_reference(read_settings(entry, values, workspace)..., workspace, place)
            else
                build_block(entry, values, workspace)
            end
            add!(m, name, block)
        catch e
            e isa InterruptException && rethrow()
            push!(problems, Problem(message_of(e); block = name, level))
        end
    end

    names = Set(get(b, "name", nothing)
    for b in get_list(doc, "blocks", Problem[]) if b isa Table)
    for (k, entry) in enumerate(get_list(doc, "connections", problems, level))
        from, to = entry isa Table ?
                   (get(entry, "from", nothing), get(entry, "to", nothing)) :
                   (nothing, nothing)
        if !(from isa AbstractString && to isa AbstractString)
            push!(problems, Problem("connection number $k needs `from` and `to`"; connection = k, level))
            continue
        end
        # A connection to a block that could not be built is not a second mistake.
        any(
            path -> (block = first(split(path, '.'));
                block in names && !haskey(m.numbers, block)),
            (from, to)) && continue
        try
            connect!(m, from => to)
            # Wires from the same output carry the same signal, so one name is enough.
            name = get(entry, "name", "")
            name isa AbstractString ||
                throw(ArgumentError("the name of a signal must be text"))
            isempty(name) || name_signal!(m, from, name)
        catch e
            e isa ArgumentError || rethrow()
            push!(problems, Problem(e.msg; connection = k, level))
        end
    end
    return m
end

function get_text(doc, key, default)
    (v = get(doc, key, default); v isa AbstractString ? String(v) : default)
end

function get_list(doc, key, problems, level = "")
    list = get(doc, key, [])
    list isa AbstractVector && return list
    push!(problems, Problem("`$key` must be a list"; level))
    return []
end

function read_variables(doc, replacements, problems)
    values = Dict{String, Any}()
    table = get(doc, "variables", Dict{String, Any}())
    if !(table isa Table)
        push!(problems, Problem("`variables` must be a table of names and values"))
        table = Dict{String, Any}()
    end
    for (name, value) in table
        try
            Base.isidentifier(name) || throw(ArgumentError("it is not a valid name"))
            values[name] = to_number(value)
        catch e
            e isa ArgumentError || rethrow()
            push!(problems, Problem("variable `$name`: $(e.msg)"))
        end
    end
    used = used_variables(doc)
    for (name, value) in pairs(replacements)
        if haskey(values, string(name)) || string(name) in used
            values[string(name)] = value
        else
            push!(problems, Problem("the model has no variable `$name`"))
        end
    end
    return values
end

# Names of the variables that blocks refer to.
function used_variables(doc)
    blocks = get(doc, "blocks", [])
    blocks isa AbstractVector || return Set{Any}()
    names = Set{Any}()
    for b in blocks, v in (b isa Table ? values(b) : ()),
        entry in (v isa Table ? (v, values(v)...) : ())
        entry isa Table || continue
        push!(names, get(entry, "param", nothing))
        get(entry, "expr", nothing) isa AbstractString &&
            union!(names, expression_names(entry["expr"]))
    end
    foreach(b -> b isa Table && haskey(b, "blocks") && union!(names, used_variables(b)), blocks)
    return names
end

function build_block(entry::Table, variables, workspace)
    values = read_settings(entry, variables, workspace)
    try
        return find_block_type(entry["type"]).build(values...)
    catch e
        e isa Union{MethodError, TypeError} || rethrow()
        throw(ArgumentError("a setting has the wrong kind of value, such as a vector where " *
                            "a single number is needed"))
    end
end

"""
    ModelReference(path; variables = (;), workspace = Main, runs = "always", states = "held", outputs = "held")

A model from its own file, used as one block. Many models, or many places in one, can use the
same file, and all follow when it changes: a model file stores only the name of the file it
uses, and reads it again each time it is loaded. Its ports are the [`Inport`](@ref) and
[`Outport`](@ref) blocks of the top diagram of that file.

`variables` replaces variables of the file, in this place only. Others come from the file, or else
from `workspace`. `runs`, `states` and `outputs` are those of a [`Subsystem`](@ref).

```julia
add!(m, "left", ModelReference("engine.toml"; variables = (max_thrust = 900,)))
add!(m, "right", ModelReference("engine.toml"))
```
"""
function ModelReference(
        path::AbstractString; variables = (;), workspace::Union{Nothing, Module} = Main,
        runs = "always", states = "held", outputs = "held")
    build_reference(path, Dict{String, Any}(string(k) => v for (k, v) in pairs(variables)),
        runs, states, outputs, workspace, Place())
end

function build_reference(file, variables, runs, states, outputs, workspace, place)
    path = reference_path(file, place.folder)
    inside = place_of_file(path, place.loading)
    last(inside.loading) in place.loading && throw(ArgumentError(
        "a model cannot use itself: $(join(basename.(inside.loading), " → "))"))
    model, problems = try
        build_model(read_document(path); variables, workspace, place = inside)
    catch e
        e isa ArgumentError || rethrow()
        throw(ArgumentError("`$file`: $(e.msg)"))
    end
    isempty(problems) ||
        throw(ArgumentError("in `$file`: " * join(map(describe, problems), "; ")))
    return Subsystem(model; runs, states, outputs, file = path, variables)
end

function reference_path(file, folder)
    isempty(file) && throw(ArgumentError("choose a model file"))
    # Opening a model must not contact another computer.
    startswith(file, r"[\\/]{2}") &&
        throw(ArgumentError("`$file` is a network address; copy the file to this computer"))
    path = normpath(joinpath(folder, file))
    isfile(path) || throw(ArgumentError("there is no file `$file` in the folder `$folder`"))
    return path
end

# The values of a block's settings, in the order of its type.
function read_settings(entry::Table, variables, workspace; ignore = ())
    type_name = get(entry, "type", nothing)
    type_name isa AbstractString || throw(ArgumentError("it has no `type`"))
    type = find_block_type(type_name)
    for key in keys(entry)
        key in ("name", "type") || key in ignore ||
            any(s -> s.name == key, type.settings) ||
            throw(ArgumentError(
                "$type_name has no setting `$key`" * (isempty(type.settings) ? "" :
                 "; it has $(quoted_list([s.name for s in type.settings]))")))
    end
    return map(type.settings) do s
        haskey(entry, s.name) || return s.default
        try
            return read_setting(s, entry[s.name], variables, workspace)
        catch e
            e isa ArgumentError || rethrow()
            throw(ArgumentError("setting `$(s.name)`: $(e.msg)"))
        end
    end
end

function read_setting(s::Setting, value, variables, workspace)
    if s.kind == :variables
        value isa Table && all(Base.isidentifier, keys(value)) ||
            throw(ArgumentError("expected names and their values"))
        number = Setting("value", :number, nothing, "")
        return Dict{String, Any}(name => read_setting(number, v, variables, workspace)
        for (name, v) in value)
    end
    if value isa Table
        name, expression = get(value, "param", nothing), get(value, "expr", nothing)
        length(value) == 1 && (name isa AbstractString || expression isa AbstractString) ||
            throw(ArgumentError(
                "write a variable as { param = \"name\" }, and an expression as { expr = \"2 * name\" }"))
        lookup(name) = haskey(variables, name) ? variables[name] :
                       workspace_value(workspace, name)
        value = name === nothing ? evaluate_expression(expression, lookup) : lookup(name)
        value isa NotDefined && throw(ArgumentError("there is no variable named `$name`" *
                            (workspace === nothing ? "" :
                             " in the model or the Julia workspace")))
        s.kind == :number && return value
    end
    s.kind == :number && return to_number(value)
    s.kind == :size && return to_size(value)
    s.kind == :parts &&
        return value isa AbstractVector ? Tuple(map(to_size, value)) : to_count(value)
    value isa AbstractString || throw(ArgumentError("expected text"))
    s.kind == :function && return workspace_function(workspace, value)
    s.kind == :choice && !(value in s.options) &&
        throw(ArgumentError("choose one of $(quoted_list(s.options)); got `$value`"))
    return String(value)
end

# Numbers, vectors as lists, and matrices as lists of rows.
to_number(v::Real) = v isa Bool ? throw(ArgumentError("expected a number, got $v")) : v
to_number(v) = throw(ArgumentError("expected a number, vector or matrix, got $(repr(v))"))
function to_number(v::AbstractVector)
    isempty(v) && throw(ArgumentError("a vector needs at least one number"))
    all(x -> x isa Real && !(x isa Bool), v) && return float.([v...])
    all(
        row -> row isa AbstractVector && !isempty(row) &&
               all(x -> x isa Real && !(x isa Bool), row), v) &&
    allequal(map(length, v)) || throw(ArgumentError(
        "a vector must hold only numbers, and a matrix rows of equal length"))
    return [float(v[i][j]) for i in eachindex(v), j in eachindex(v[1])]
end

function to_count(v)
    v isa Integer && !(v isa Bool) && 1 <= v <= 1000 ? Int(v) :
    throw(ArgumentError("expected a whole number from 1 to 1000"))
end
function to_size(v::AbstractVector)
    length(v) <= 2 ? Tuple(map(to_count, v)) :
    throw(ArgumentError("a size has at most two dimensions"))
end
to_size(v) = (to_count(v),)

# ---- Model to document ----

# `folder` is where the file will be, for the names of other files.
function document(m::Model; folder = nothing)
    Dict{String, Any}(
        "format_version" => FORMAT_VERSION, "name" => m.name, level_document(m, folder)...,
        (isempty(m.points) ? () :
         ("linear_points" =>
            [Dict{String, Any}("signal" => p.signal, "type" => p.type) for p in m.points],))...)
end

function level_document(m::Model, folder)
    blocks = map(m.names, m.blocks) do name, b
        type = find_block_type(b)
        entry = Dict{String, Any}("name" => name, "type" => type.name)
        for (s, value) in zip(type.settings, type.values(b))
            isequal(value, s.default) || (entry[s.name] = plain(value))
        end
        if type.name == "ModelReference"
            entry["file"] = file_name_from(b.file, folder)
        elseif b isa Subsystem
            merge!(entry, level_document(b.model, folder))
        end
        entry
    end
    connections = [Dict{String, Any}("from" => output_name(m, m.sources[(i, j)]),
                       "to" => "$(m.names[i]).$(p.name)", (haskey(m.signals, m.sources[(
                           i, j)]) ? ("name" => m.signals[m.sources[(i, j)]],) : ())...)
                   for (i, b) in enumerate(m.blocks)
                   for (j, p) in enumerate(inports(b)) if haskey(m.sources, (i, j))]
    return Dict{String, Any}("blocks" => blocks, "connections" => connections)
end

# Always with `/`, so that the file also works on other systems.
function file_name_from(path, folder)
    same_drive = folder !== nothing &&
                 lowercase(first(splitdrive(path))) == lowercase(first(splitdrive(folder)))
    return replace(same_drive ? relpath(path, folder) : path, Base.Filesystem.path_separator => "/")
end

plain(v::AbstractFloat) = Float64(v)
plain(v::Table) = Dict{String, Any}(name => plain(x) for (name, x) in v)
plain(v::Union{Integer, AbstractString}) = v
function plain(f::Function)
    name = string(nameof(f))
    Base.isidentifier(name) ||
        throw(ArgumentError("a function without a name cannot be saved; write `function name(...)`"))
    return name
end
plain(v::Union{Tuple, AbstractVector}) = Any[plain(x) for x in v]
plain(v::AbstractMatrix) = Any[plain(collect(row)) for row in eachrow(v)]

# ---- Document to text ----

# Written by hand rather than with TOML.print, to keep blocks in order and to
# put the same things in the same places, so that changes show clearly in Git.
function format_document(doc::Table)
    io = IOBuffer()
    println(io, "format_version = ", FORMAT_VERSION)
    print_entry(io, "name", get_text(doc, "name", "untitled"))
    for key in ("simulation", "variables", "analysis")
        print_table(io, "[$key]", get(doc, key, Dict{String, Any}()))
    end
    for entry in get(doc, "linear_points", [])
        print_table(io, "[[linear_points]]", entry; order = ["signal", "type"])
    end
    print_level(io, doc, "")
    return String(take!(io))
end

# TOML writes the blocks inside a subsystem as `[[blocks.blocks]]`, straight after it.
function print_level(io, doc, path)
    blocks = get(doc, "blocks", [])
    for entry in blocks
        settings = Any[]
        k = findfirst(t -> t.name == get(entry, "type", nothing), LIBRARY)
        k === nothing || append!(settings, s.name for s in LIBRARY[k].settings)
        inside = get(entry, "type", nothing) == "Subsystem"
        own = inside ? filter(((key, _),) -> !(key in INNER_KEYS), entry) : entry
        print_table(io, "[[$(path)blocks]]", own; order = ["name"; "type"; settings])
        inside && print_level(io, entry, "$(path)blocks.")
    end
    for entry in get(doc, "connections", [])
        print_table(io, "[[$(path)connections]]", entry; order = ["from", "to", "name"])
    end
    layout = get(doc, "layout", Dict{String, Any}())
    for name in (get(b, "name", "") for b in blocks)
        haskey(layout, name) &&
            print_table(io, "[$(path)layout.$(toml_key(name))]", layout[name]; order = [
                "x", "y"])
    end
end

const INNER_KEYS = ("blocks", "connections", "layout")

function print_table(io, heading, table; order = String[])
    isempty(table) && return
    println(io, "\n", heading)
    rank(key) = something(findfirst(==(key), order), length(order) + 1)
    for key in sort!(collect(keys(table)); by = key -> (rank(key), key))
        print_entry(io, key, table[key])
    end
end

print_entry(io, key, value) = println(io, toml_key(key), " = ", toml_value(value))

toml_key(key) = occursin(r"^[A-Za-z0-9_-]+$", key) ? key : toml_value(key)
toml_value(v::Bool) = string(v)
toml_value(v::Integer) = string(v)
function toml_value(v::AbstractFloat)
    isnan(v) ? "nan" : isinf(v) ? (v > 0 ? "inf" : "-inf") : string(Float64(v))
end
toml_value(v::AbstractVector) = "[" * join(map(toml_value, v), ", ") * "]"
function toml_value(v::Table)
    "{ " *
    join(
        ("$(toml_key(k)) = $(toml_value(x))"
        for (k, x) in sort!(collect(v); by = first)), ", ") * " }"
end
function toml_value(v::AbstractString)
    io = IOBuffer()
    TOML.print(io, Dict("k" => String(v)))
    return chomp(String(take!(io)))[5:end]
end
