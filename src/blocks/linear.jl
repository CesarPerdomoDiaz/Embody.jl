# Remove leading zeros, which would otherwise overstate the order of a polynomial.
function trim_polynomial(p)
    first_nonzero = findfirst(!iszero, p)
    return first_nonzero === nothing ? p[end:end] : p[first_nonzero:end]
end

"""
    TransferFunction(num, den)

A linear system given by the coefficients of its transfer function, highest power
of `s` first: `TransferFunction([2], [1, 3, 5])` is `2 / (s² + 3s + 5)`.

The numerator's order must not exceed the denominator's. All states start at zero.

Ports: input `in` and output `out`, both scalars.
"""
struct TransferFunction{T <: Real} <: AbstractBlock
    num::Vector{T}
    den::Vector{T}
    # x₁' = u - Σ aₖxₖ, xₖ' = xₖ₋₁ and y = Σ cₖxₖ + du
    a::Vector{T}
    c::Vector{T}
    d::T

    function TransferFunction(num::Union{Real, AbstractVector{<:Real}},
            den::Union{Real, AbstractVector{<:Real}})
        n, m = map(p -> vec(collect(float.(p))), (num, den))
        (isempty(n) || isempty(m)) &&
            throw(ArgumentError("a polynomial needs at least one coefficient"))
        all(isfinite, n) && all(isfinite, m) || throw(ArgumentError(
            "transfer function coefficients must be finite"))
        T = promote_type(eltype(n), eltype(m))
        top, bottom = trim_polynomial(Vector{T}(n)), trim_polynomial(Vector{T}(m))
        iszero(bottom[1]) && throw(ArgumentError("the denominator is zero"))
        length(top) <= length(bottom) || throw(ArgumentError(
            "the numerator has a higher order ($(length(top) - 1)) than the denominator " *
            "($(length(bottom) - 1)), which would mean differentiating the input"))

        a = bottom ./ bottom[1]
        b = [zeros(T, length(bottom) - length(top)); top] ./ bottom[1]
        return new{T}(n, m, a[2:end], b[2:end] .- b[1] .* a[2:end], b[1])
    end
end

inports(::TransferFunction) = (Port(:in),)
outports(::TransferFunction) = (Port(:out),)
feedthrough(b::TransferFunction) = (!iszero(b.d),)
initial_continuous(b::TransferFunction) = zero(b.a)

function outputs!(y, b::TransferFunction, x, z, u, t)
    y[1][] = zero(eltype(y[1]))
    for k in eachindex(b.c)
        y[1][] += b.c[k] * x[k]
    end
    iszero(b.d) || (y[1][] += b.d * u[1][])
    return nothing
end

function derivatives!(dx, b::TransferFunction, x, z, u, t)
    isempty(b.a) && return nothing
    dx[1] = u[1][]
    for k in eachindex(b.a)
        dx[1] -= b.a[k] * x[k]
    end
    for k in 2:length(b.a)
        dx[k] = x[k - 1]
    end
    return nothing
end

const RealArray = Union{Real, AbstractVector{<:Real}, AbstractMatrix{<:Real}}

"""
    StateSpace(A, B, C, D = 0; x0 = 0)

A linear system in state-space form, starting from the state `x0`:

    x' = A x + B u
    y  = C x + D u

With `n` states, `m` inputs and `p` outputs, `A` is `n × n`, `B` is `n × m`, `C` is
`p × n` and `D` is `p × m`. Where only one shape is possible, `B`, `C` and `D` can
also be given as vectors or numbers. `D = 0` means no direct path, whatever its size.
A single number for `x0` applies to every state.

    StateSpace([0 1; -4 -0.8], [0, 4], [1 0])                  # one input, one output
    StateSpace(A, B, [1 0; 0 1]; x0 = [0.1, 0])                # outputs both states

Ports: input `in` and output `out`. A single input or output is a scalar, and
several are a vector.
"""
struct StateSpace{T <: Real} <: AbstractBlock
    A::Matrix{T}
    B::Matrix{T}
    C::Matrix{T}
    D::Matrix{T}
    x0::Vector{T}
    direct::Bool    # whether D is not zero

    function StateSpace(A::RealArray, B::RealArray, C::RealArray,
            D::RealArray = 0.0; x0::RealArray = 0.0)
        n = size(A, 1)
        n > 0 && size(A, 2) == n || throw(ArgumentError(
            "A must be square, with a row and a column for each state; got a $(describe_size(size(A)))"))
        b = as_matrix("B", B, n, nothing)
        c = as_matrix("C", C, nothing, n)
        d = D isa Real && iszero(D) ? zeros(size(c, 1), size(b, 2)) :
            as_matrix("D", D, size(c, 1), size(b, 2))
        start = x0 isa Real ? fill(x0, n) : x0
        size(start) == (n,) || throw(ArgumentError(
            "x0 needs one value for each of the $n state(s); got a $(describe_size(size(start)))"))

        T = float(promote_type(eltype(A), eltype(b), eltype(c), eltype(d), eltype(start)))
        a = Matrix{T}(reshape(A isa Real ? [A] : A, n, n))
        for (name, values) in (("A", a), ("B", b), ("C", c), ("D", d), ("x0", start))
            all(isfinite, values) ||
                throw(ArgumentError("$name must hold only finite numbers"))
        end
        # `Matrix{T}` and `Vector{T}` copy, so later changes to the arguments have no effect.
        return new{T}(
            a, Matrix{T}(b), Matrix{T}(c), Matrix{T}(d), Vector{T}(start), !all(iszero, d))
    end
end

# Read a number, vector or matrix as a matrix with the given rows and columns, where
# `nothing` means any number of them.
function as_matrix(name, v, rows, columns)
    fits(size) = (rows === nothing || size[1] == rows) &&
                 (columns === nothing || size[2] == columns)
    shapes = v isa AbstractMatrix ? [size(v)] : [(length(v), 1), (1, length(v))]
    k = isempty(v) ? nothing : findfirst(fits, shapes)
    if k === nothing
        need = join(
            ["$count $what(s)"
             for (count, what) in ((rows, "row"), (columns, "column")) if count !== nothing],
            " and ")
        throw(ArgumentError("$name needs $need to match the other matrices; got a $(describe_size(size(v)))"))
    end
    return reshape(v isa Real ? [v] : v, shapes[k])
end

port_size(count) = count == 1 ? () : (count,)

inports(b::StateSpace) = (Port(:in; size = port_size(size(b.B, 2))),)
outports(b::StateSpace) = (Port(:out; size = port_size(size(b.C, 1))),)
feedthrough(b::StateSpace) = (b.direct,)
initial_continuous(b::StateSpace) = copy(b.x0)

# Adds M * v to `result`. Unlike `mul!`, it also takes the array of a scalar port.
function add_product!(result, M, v)
    for j in axes(M, 2), i in axes(M, 1)

        result[i] += M[i, j] * v[j]
    end
end

function outputs!(y, b::StateSpace, x, z, u, t)
    fill!(y[1], 0)
    add_product!(y[1], b.C, x)
    b.direct && add_product!(y[1], b.D, u[1])
    return nothing
end

function derivatives!(dx, b::StateSpace, x, z, u, t)
    fill!(dx, 0)
    add_product!(dx, b.A, x)
    add_product!(dx, b.B, u[1])
    return nothing
end
