# Named signals, written as text: "position[3], attitude[3,3], mass".

function parse_signals(text::AbstractString)
    signals = Pair{Symbol, Dims}[]
    # Split at commas that are not inside brackets.
    for part in split(strip(text), r",(?![^\[]*\])"; keepempty = false)
        found = match(r"^\s*([^\s\[\]]+)\s*(?:\[\s*(\d+)\s*(?:,\s*(\d+)\s*)?\])?\s*$", part)
        found !== nothing && Base.isidentifier(found[1]) || throw(ArgumentError(
            "cannot read the signal $(repr(strip(part))); write names with sizes, such as \"position[3], mass\""))
        size = Tuple(parse(Int, d) for d in (found[2], found[3]) if d !== nothing)
        all(>(0), size) || throw(ArgumentError("signal `$(found[1])` has a size of 0"))
        push!(signals, Symbol(found[1]) => size)
    end
    isempty(signals) &&
        throw(ArgumentError("name at least one signal, such as \"position[3], mass\""))
    allunique(first.(signals)) ||
        throw(ArgumentError("signal names must be unique; got $(repr(text))"))
    return signals
end

function write_signals(signals)
    join(
        (isempty(size) ? "$name" : "$name[$(join(size, ","))]"
        for (name, size) in signals), ", ")
end
signal_ports(signals) = Tuple(Port(name; size) for (name, size) in signals)
function bus_port(name, signals)
    Port(name; size = (sum(prod ∘ last, signals),), bus = write_signals(signals))
end

"""
    BusCreator(signals)

Joins named signals into one bus, so that a single wire can carry them. `signals` lists
names, with a size for those that are not scalars:
`BusCreator("position[3], velocity[3], mass")`.

A bus is a vector underneath, so it can also be shown in a scope or go through a
delay. Connecting it to a [`BusSelector`](@ref) with a different list is an error.

Ports: one input for each signal, with its name, and output `bus`.
"""
struct BusCreator <: AbstractBlock
    signals::Vector{Pair{Symbol, Dims}}
end
BusCreator(signals::AbstractString) = BusCreator(parse_signals(signals))

inports(b::BusCreator) = signal_ports(b.signals)
outports(b::BusCreator) = (bus_port(:bus, b.signals),)
outputs!(y, ::BusCreator, x, z, u, t) = join_parts!(y[1], 1, u)

"""
    BusSelector(signals, select = all of them)

Takes signals out of a bus by name. `signals` is the same list as in the
[`BusCreator`](@ref), and `select` names the ones wanted:
`BusSelector("position[3], velocity[3], mass", "mass, position")`.

Ports: input `bus`, and one output for each selected signal, with its name.
"""
struct BusSelector <: AbstractBlock
    signals::Vector{Pair{Symbol, Dims}}
    selected::Vector{Pair{Symbol, Dims}}
    offsets::Vector{Int}
end

function BusSelector(signals::AbstractString, select::AbstractString = "")
    all = parse_signals(signals)
    names = isempty(strip(select)) ? first.(all) : Symbol.(strip.(split(select, ",")))
    allunique(names) || throw(ArgumentError("a signal is selected twice"))
    positions = map(names) do name
        k = findfirst(==(name) ∘ first, all)
        k === nothing &&
            throw(ArgumentError("the bus has no signal `$name`; it has $(quoted_list(first.(all)))"))
        k
    end
    return BusSelector(all, all[positions], [sum(prod ∘ last, all[1:(k - 1)]; init = 0)
                                             for k in positions])
end

inports(b::BusSelector) = (bus_port(:bus, b.signals),)
outports(b::BusSelector) = signal_ports(b.selected)
outputs!(y, b::BusSelector, x, z, u, t) = pick_parts!(y, b.offsets, 1, u[1])

pick_parts!(::Tuple{}, offsets, k, whole) = nothing
function pick_parts!(parts::Tuple, offsets, k, whole)
    copyto!(first(parts), 1, whole, offsets[k] + 1, length(first(parts)))
    return pick_parts!(Base.tail(parts), offsets, k + 1, whole)
end

"""
    Selector(indices, n)

Picks elements out of an `n`-element vector, in the order given: `Selector([3, 1], 4)`
outputs elements 3 and 1. To pick by name, use [`BusSelector`](@ref).

Ports: input `in` and output `out`, which is a scalar for a single index.
"""
struct Selector <: AbstractBlock
    indices::Vector{Int}
    n::Int

    function Selector(indices::Union{Real, AbstractArray{<:Real}}, n::Integer)
        list = indices isa Real ? [indices] : vec(indices)
        !isempty(list) && all(k -> isinteger(k) && 1 <= k <= n, list) ||
            throw(ArgumentError(
                "indices must be whole numbers from 1 to $n, the number of input elements"))
        return new(Int.(list), n)
    end
end

inports(b::Selector) = (Port(:in; size = (b.n,)),)
outports(b::Selector) = (Port(:out; size = port_size(length(b.indices))),)
function outputs!(y, b::Selector, x, z, u, t)
    for (k, i) in enumerate(b.indices)
        y[1][k] = u[1][i]
    end
    return nothing
end
