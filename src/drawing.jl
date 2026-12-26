# What the editor knows about a model besides its blocks: where they are, the variables, expressions
# such as `Kp` in settings, and the stop time. It stays with the model, so a model can move between the
# editor, Julia code and files without losing it. Design: docs/design/002-editor.md.

const DRAWING_NUMBERS = Threads.Atomic{Int}(0)
function Drawing(document, known; path = nothing, text = nothing)
    Drawing(document, known, path, text, Threads.atomic_add!(DRAWING_NUMBERS, 1) + 1)
end
function with_document(d::Drawing, document, known)
    Drawing(document, known; d.path, d.text)
end

# The model as a document with its drawing. What was changed in Julia since is taken from the model.
function drawn_document(m::Model; folder = nothing)
    current = document(m; folder)
    m.drawing === nothing && return current
    drawn = m.drawing.document
    # The settings in `document` that belong to the whole model, such as `variables`.
    kept = filter(((key, _),) -> !haskey(current, key) && key != "linear_points", drawn)
    return merge(kept, current, merge_level(drawn, m.drawing.known, current))
end

# `old` is a diagram as drawn, `known` what the model had then, and `new` what it has now.
function merge_level(old, known, new)
    merged = Dict{String, Any}()
    haskey(old, "layout") && (merged["layout"] = old["layout"])
    find(level, name) = (list = get(level, "blocks", []);
        k = findfirst(b -> b isa Table && get(b, "name", nothing) == name, list);
        k === nothing ? nothing : list[k])
    # Files are written relative to a folder that can differ, so they always come from the model.
    own(b) = Dict{String, Any}(k => v for (k, v) in b if !(k in INNER_KEYS) && k != "file")
    merged["blocks"] = map(new["blocks"]) do b
        drawn, before = find(old, b["name"]), find(known, b["name"])
        (drawn === nothing || before === nothing || drawn["type"] != b["type"]) && return b
        entry = isequal(own(before), own(b)) ? own(drawn) : own(b)
        haskey(b, "file") && (entry["file"] = b["file"])
        return haskey(b, "blocks") ? merge(entry, merge_level(drawn, before, b)) : entry
    end
    merged["connections"] = new["connections"]
    return merged
end

# The drawing of a model as it is now, after any changes made in Julia.
function current_drawing!(m::Model)
    known = document(m)
    d = m.drawing
    d !== nothing && isequal(d.known, known) && return d
    # The files that a model names are relative to its own.
    folder = d === nothing || d.path === nothing ? nothing : dirname(d.path)
    drawn = drawn_document(m; folder)
    return m.drawing = d === nothing ? Drawing(drawn, known) :
                       with_document(d, drawn, known)
end

# Remember how a model looks in a file. `variables` were given in place of the stored ones.
function keep_drawing!(m::Model, doc, path, text; variables = (;))
    known = try
        document(m)
    catch e         # a function without a name, for example, has no document
        e isa ArgumentError || rethrow()
        return m
    end
    if !isempty(variables)
        doc = copy(doc)
        doc["variables"] = merge(get(doc, "variables", Dict{String, Any}()),
            Dict{String, Any}(string(name) => plain(v) for (name, v) in pairs(variables)))
    end
    m.drawing = Drawing(doc, known; path = abspath(path), text)
    return m
end

# The file was written, which does not change the drawing itself.
function remember_file!(m::Model, path, text)
    d = m.drawing
    return m.drawing = Drawing(d.document, d.known, abspath(path), text, d.number)
end

# Take a change made in the editor: the same `Model`, with the contents of `new`.
function replace_model!(m::Model, new::Model, doc)
    known = document(new)
    d = m.drawing
    if !isequal(d.known, known)
        for field in (:name, :names, :blocks, :numbers, :sources, :points, :gates, :signals)
            setfield!(m, field, getfield(new, field))
        end
    end
    return m.drawing = with_document(d, doc, known)
end
