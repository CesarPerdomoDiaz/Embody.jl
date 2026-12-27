# Linear analysis points: marks on signals that say where a linear model begins and ends.

# What each type does to a signal, in this order: measure it, cut it, add an input to it,
# measure it again.
const POINT_TYPES = Dict(
    "input" => (before = false, cut = false, add = true, after = false),
    "output" => (before = false, cut = false, add = false, after = true),
    "openinput" => (before = false, cut = true, add = true, after = false),
    "openoutput" => (before = true, cut = true, add = false, after = false),
    "loopbreak" => (before = false, cut = true, add = false, after = false),
    "looptransfer" => (before = true, cut = true, add = true, after = false),
    "sensitivity" => (before = false, cut = false, add = true, after = true),
    "compsensitivity" => (before = true, cut = false, add = true, after = false))
const POINT_NAMES = ["input", "output", "openinput", "openoutput", "loopbreak",
    "looptransfer", "sensitivity", "compsensitivity"]

# Made by `linio`.
struct LinearPoint
    signal::String
    type::String

    function LinearPoint(signal::AbstractString, type::AbstractString)
        type in POINT_NAMES ||
            throw(ArgumentError("unknown type of linear point `$type`; use one of $(quoted_list(POINT_NAMES))"))
        return new(signal, type)
    end
end
"""
    linio(signal, type = "input")

A linear analysis point for [`linearise`](@ref), like `linio` in MATLAB. `signal` is an
output such as `"controller/gain.out"`; the port can be left out if there is only one.

| Type | Meaning |
|---|---|
| `"input"` | add an input to the signal |
| `"output"` | measure the signal |
| `"openinput"` | cut the wire, and put the input after the cut |
| `"openoutput"` | measure the signal, and cut the wire after that |
| `"loopbreak"` | cut the wire, which then stays at its value |
| `"looptransfer"` | measure, cut, and put an input after the cut: the open-loop response around a loop |
| `"sensitivity"` | add an input, and measure after it |
| `"compsensitivity"` | measure, and add an input after that |

A loop's own minus sign is part of `looptransfer` and `compsensitivity`: for negative
feedback with loop gain `L` they give `-L` and `-L / (1 + L)`.

Points can also be marked in the editor by right-clicking a wire. See [`setlinio!`](@ref).
"""
linio(signal::AbstractString, type::AbstractString = "input") = LinearPoint(signal, type)
function Base.show(io::IO, point::LinearPoint)
    print(io, "linio(", repr(point.signal), ", ", repr(point.type), ")")
end
function Base.show(io::IO, ::MIME"text/plain", points::Vector{LinearPoint})
    isempty(points) && return print(io, "No linear analysis points")
    print_lines(io,
        ["Linear analysis points"; "";
         table_lines(["Signal", "Type"], [[point.signal, point.type] for point in points])])
end

# The full name of a signal, when its port was left out: `out`, else `in`, else the only one.
function signal_key(signals, name)
    haskey(signals, name) && return String(name)
    occursin('.', name) && return nothing
    for port in ("out", "in")
        haskey(signals, "$name.$port") && return "$name.$port"
    end
    found = [key for key in keys(signals) if startswith(key, "$name.")]
    return length(found) == 1 ? only(found) : nothing
end
