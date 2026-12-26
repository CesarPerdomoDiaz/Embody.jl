# How results look at the Julia prompt: a title, then tables with headings and short numbers.

# A number as text: 5 digits, more if it has a longer whole part, and no `.0`.
neat(v::Integer) = string(v)
function neat(v::Real)
    isfinite(v) || return isnan(v) ? "NaN" : v > 0 ? "Inf" : "-Inf"
    isinteger(v) && abs(v) < 1e9 && return string(Int(v))
    plain(x) = replace(string(x), r"\.0$" => "")
    if 1e-4 <= abs(v) < 1e9
        digits = max(5, ndigits(trunc(Int, v)) + 1)
        return plain(round(Float64(v); sigdigits = digits))
    end
    power = floor(Int, log10(abs(v)))
    front = round(v / exp10(power); digits = 4)
    abs(front) >= 10 && (front /= 10; power += 1)
    return "$(plain(front))e$power"
end
function neat(v::Complex)
    iszero(imag(v)) && return neat(real(v))
    return string(neat(real(v)), signbit(imag(v)) ? " - " : " + ", neat(abs(imag(v))), "i")
end
neat(v) = string(v)
function neat(v::AbstractArray)
    length(v) == 1 && return neat(only(v))
    # One input and one output give arrays such as 400 × 1 × 1, which are just lists.
    v = length(v) == size(v, 1) ? vec(v) : v
    v isa AbstractVector && length(v) <= 6 && return "[" * join(neat.(v), ", ") * "]"
    v isa AbstractMatrix && length(v) <= 16 &&
        return "[" * join((join(neat.(row), " ") for row in eachrow(v)), "; ") * "]"
    numbers = filter(x -> x isa Real && isfinite(x), vec(v))
    size_text = v isa AbstractVector ? "$(length(v)) values" :
                join(size(v), " × ") * " values"
    isempty(numbers) && return size_text
    low, high = extrema(numbers)
    return "$size_text, $(neat(low)) to $(neat(high))"
end

counted(n, what) = string(n, " ", what, n == 1 ? "" : "s")

# A table as lines, set in by 2 spaces. Columns of numbers go to the right. A column with nothing in
# it is left out. `most` limits the rows shown.
function table_lines(headings, rows; right = Int[], most = typemax(Int))
    isempty(rows) && return String[]
    keep = [k for k in eachindex(headings) if any(row -> !isempty(row[k]), rows)]
    shown = first(rows, most)
    widths = Dict(k => maximum(textwidth, (headings[k], (row[k] for row in shown)...))
    for k in keep)
    pad(text, k) = (space = " "^(widths[k] - textwidth(text));
        k in right ? space * text : text * space)
    line(cells) = rstrip("  " * join((pad(cells[k], k) for k in keep), "   "))
    lines = [line(headings), line(Dict(k => "─"^widths[k] for k in keep))]
    append!(lines, line.(shown))
    length(rows) > most && push!(lines, "  ... and $(length(rows) - most) more")
    return lines
end

# Names without the subsystems they are in, unless that makes two the same.
function short_names(names)
    ends = [last(split(name, '/')) for name in names]
    return allunique(ends) ? ends : names
end

# A matrix with the names of its rows and columns. One too wide for the window is shown in parts.
function matrix_lines(name, matrix, row_names, column_names; width = typemax(Int))
    row_names, column_names = short_names(row_names), short_names(column_names)
    # What rounding leaves in place of a 0 would only distract.
    smallest = eps() * maximum(x -> isfinite(x) ? abs(x) : 0.0, matrix)
    cells = [abs(x) < smallest ? "0" : neat(x) for x in matrix]
    first_width = maximum(textwidth, row_names)
    widths = [max(textwidth(column_names[j]), maximum(textwidth, view(cells, :, j)))
              for j in axes(cells, 2)]
    lines, from = String[], 1
    while from <= length(widths)
        to, used = from, 4 + first_width + 3 + widths[from]
        while to < length(widths) && used + 3 + widths[to + 1] <= width
            to += 1
            used += 3 + widths[to]
        end
        part = from == 1 && to == length(widths) ? "" :
               from == to ? "   (column $from)" : "   (columns $from to $to)"
        push!(lines, "", "  $name =$part")
        row(first, texts) = "    " * rpad(first, first_width) *
                            join("   " * lpad(texts[j], widths[j]) for j in from:to)
        push!(lines, row("", column_names))
        append!(lines, (row(row_names[i], view(cells, i, :)) for i in axes(cells, 1)))
        from = to + 1
    end
    return lines
end

# How much room there is: at the prompt that of the window, and otherwise no limit.
room(io) = get(io, :limit, false) ? displaysize(io) : (typemax(Int), typemax(Int))
most_rows(io) = (rows = room(io)[1]; rows == typemax(Int) ? rows : max(10, rows - 10))

# Print the lines of a display. Those that are not set in are titles.
function print_lines(io::IO, lines)
    for (k, line) in enumerate(lines)
        k == 1 || println(io)
        title = !isempty(line) && !startswith(line, ' ')
        title ? printstyled(io, line; bold = true) : print(io, line)
    end
end

"""
    Measurements

What [`step_info`](@ref), [`signal_statistics`](@ref), [`spectrum`](@ref) and similar functions
return: named values that are shown as a list. Take one with `info.rise_time`, see their names with
`keys(info)`, and get them all as a named tuple with `NamedTuple(info)`.
"""
struct Measurements{T <: NamedTuple}
    title::String
    units::Dict{Symbol, String}
    values::T
end
function Measurements(title, values; units...)
    Measurements(title, Dict{Symbol, String}(units), values)
end

Core.NamedTuple(m::Measurements) = getfield(m, :values)
Base.getproperty(m::Measurements, name::Symbol) = getproperty(NamedTuple(m), name)
Base.propertynames(m::Measurements) = keys(m)
Base.keys(m::Measurements) = keys(NamedTuple(m))
Base.values(m::Measurements) = values(NamedTuple(m))
Base.pairs(m::Measurements) = pairs(NamedTuple(m))
Base.haskey(m::Measurements, name::Symbol) = haskey(NamedTuple(m), name)
Base.length(m::Measurements) = length(NamedTuple(m))
Base.getindex(m::Measurements, key) = NamedTuple(m)[key]
Base.iterate(m::Measurements, state...) = iterate(NamedTuple(m), state...)
Base.merge(a::NamedTuple, m::Measurements) = merge(a, NamedTuple(m))
Base.:(==)(a::Measurements, b::Measurements) = NamedTuple(a) == NamedTuple(b)
Base.isequal(a::Measurements, b::Measurements) = isequal(NamedTuple(a), NamedTuple(b))
Base.hash(m::Measurements, h::UInt) = hash(NamedTuple(m), h)
Base.show(io::IO, m::Measurements) = show(io, NamedTuple(m))

function Base.show(io::IO, ::MIME"text/plain", m::Measurements)
    units = getfield(m, :units)
    width = maximum(k -> length(string(k)), keys(m))
    lines = map(collect(pairs(m))) do (name, value)
        unit = haskey(units, name) && !(value isa Real && isnan(value)) ?
               " " * units[name] : ""
        "  $(lpad(name, width)):  $(neat(value))$unit"
    end
    print_lines(io, [getfield(m, :title); ""; lines])
end
