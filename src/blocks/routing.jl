function check_part_sizes(what, sizes)
    !isempty(sizes) && all(s -> length(s) <= 1, sizes) || throw(ArgumentError(
        "$what needs at least one part, and each must be a scalar or a vector"))
    return sizes
end

"""
    Mux(n)
    Mux(sizes...)

Joins signals into one vector. `Mux(3)` joins three scalars. Give sizes to join
vectors too: `Mux((3,), ())` joins a 3-vector and a scalar into a 4-vector.

Ports: inputs `in1`, `in2`, … and output `out`.
"""
struct Mux{S <: Tuple} <: AbstractBlock
    sizes::S

    Mux(sizes::Dims...) = new{typeof(sizes)}(check_part_sizes("Mux", sizes))
end

Mux(n::Integer) = Mux(ntuple(_ -> (), n)...)

inports(b::Mux) = numbered_ports(:in, b.sizes)
outports(b::Mux) = (Port(:out; size = (sum(prod, b.sizes),)),)

outputs!(y, ::Mux, x, z, u, t) = join_parts!(y[1], 1, u)

join_parts!(whole, k, ::Tuple{}) = nothing
function join_parts!(whole, k, parts::Tuple)
    part = first(parts)
    copyto!(whole, k, part, 1, length(part))
    return join_parts!(whole, k + length(part), Base.tail(parts))
end

"""
    Demux(n)
    Demux(sizes...)

Splits a vector into parts, the reverse of [`Mux`](@ref). `Demux(3)` splits a
3-vector into three scalars, and `Demux((3,), ())` splits a 4-vector into a
3-vector and a scalar. `Demux(1)` turns a 1-element vector into a scalar.

Ports: input `in` and outputs `out1`, `out2`, ….
"""
struct Demux{S <: Tuple} <: AbstractBlock
    sizes::S

    Demux(sizes::Dims...) = new{typeof(sizes)}(check_part_sizes("Demux", sizes))
end

Demux(n::Integer) = Demux(ntuple(_ -> (), n)...)

inports(b::Demux) = (Port(:in; size = (sum(prod, b.sizes),)),)
outports(b::Demux) = numbered_ports(:out, b.sizes)

outputs!(y, ::Demux, x, z, u, t) = split_parts!(y, 1, u[1])

split_parts!(::Tuple{}, k, whole) = nothing
function split_parts!(parts::Tuple, k, whole)
    part = first(parts)
    copyto!(part, 1, whole, k, length(part))
    return split_parts!(Base.tail(parts), k + length(part), whole)
end
