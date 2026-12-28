# Remove leading zeros, which would otherwise overstate the order of a polynomial.
function trim_polynomial(polynomial)
    firstNonzero = findfirst(!iszero, polynomial)
    return firstNonzero === nothing ? polynomial[end:end] : polynomial[firstNonzero:end]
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
        numerator, denominator = map(polynomial -> vec(collect(float.(polynomial))), (
            num, den))
        (isempty(numerator) || isempty(denominator)) &&
            throw(ArgumentError("a polynomial needs at least one coefficient"))
        all(isfinite, numerator) && all(isfinite, denominator) || throw(ArgumentError(
            "transfer function coefficients must be finite"))
        T = promote_type(eltype(numerator), eltype(denominator))
        top, bottom = trim_polynomial(Vector{T}(numerator)),
        trim_polynomial(Vector{T}(denominator))
        iszero(bottom[1]) && throw(ArgumentError("the denominator is zero"))
        length(top) <= length(bottom) || throw(ArgumentError(
            "the numerator has a higher order ($(length(top) - 1)) than the denominator " *
            "($(length(bottom) - 1)), which would mean differentiating the input"))

        a = bottom ./ bottom[1]
        b = [zeros(T, length(bottom) - length(top)); top] ./ bottom[1]
        return new{T}(numerator, denominator, a[2:end], b[2:end] .- b[1] .* a[2:end], b[1])
    end
end

inports(::TransferFunction) = (Port(:in),)
outports(::TransferFunction) = (Port(:out),)
feedthrough(block::TransferFunction) = (!iszero(block.d),)
initial_continuous(block::TransferFunction) = zero(block.a)

function outputs!(y, block::TransferFunction, x, z, u, t)
    y[1][] = zero(eltype(y[1]))
    for k in eachindex(block.c)
        y[1][] += block.c[k] * x[k]
    end
    iszero(block.d) || (y[1][] += block.d * u[1][])
    return nothing
end

function derivatives!(dx, block::TransferFunction, x, z, u, t)
    isempty(block.a) && return nothing
    dx[1] = u[1][]
    for k in eachindex(block.a)
        dx[1] -= block.a[k] * x[k]
    end
    for k in 2:length(block.a)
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
        stateCount = size(A, 1)
        stateCount > 0 && size(A, 2) == stateCount || throw(ArgumentError(
            "A must be square, with a row and a column for each state; got a $(describe_size(size(A)))"))
        b = as_matrix("B", B, stateCount, nothing)
        c = as_matrix("C", C, nothing, stateCount)
        d = D isa Real && iszero(D) ? zeros(size(c, 1), size(b, 2)) :
            as_matrix("D", D, size(c, 1), size(b, 2))
        start = x0 isa Real ? fill(x0, stateCount) : x0
        size(start) == (stateCount,) || throw(ArgumentError(
            "x0 needs one value for each of the $stateCount state(s); got a $(describe_size(size(start)))"))

        T = float(promote_type(eltype(A), eltype(b), eltype(c), eltype(d), eltype(start)))
        a = Matrix{T}(reshape(A isa Real ? [A] : A, stateCount, stateCount))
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
function as_matrix(name, value, rows, columns)
    fits(size) = (rows === nothing || size[1] == rows) &&
                 (columns === nothing || size[2] == columns)
    shapes = value isa AbstractMatrix ? [size(value)] :
             [(length(value), 1), (1, length(value))]
    k = isempty(value) ? nothing : findfirst(fits, shapes)
    if k === nothing
        need = join(
            ["$count $what(s)"
             for (count, what) in ((rows, "row"), (columns, "column")) if count !== nothing],
            " and ")
        throw(ArgumentError("$name needs $need to match the other matrices; got a $(describe_size(size(value)))"))
    end
    return reshape(value isa Real ? [value] : value, shapes[k])
end

port_size(count) = count == 1 ? () : (count,)

inports(block::StateSpace) = (Port(:in; size = port_size(size(block.B, 2))),)
outports(block::StateSpace) = (Port(:out; size = port_size(size(block.C, 1))),)
feedthrough(block::StateSpace) = (block.direct,)
initial_continuous(block::StateSpace) = copy(block.x0)

# Adds M * vector to `result`. Unlike `mul!`, it also takes the array of a scalar port.
function add_product!(result, M, vector)
    for j in axes(M, 2), i in axes(M, 1)

        result[i] += M[i, j] * vector[j]
    end
end

function outputs!(y, block::StateSpace, x, z, u, t)
    fill!(y[1], 0)
    add_product!(y[1], block.C, x)
    block.direct && add_product!(y[1], block.D, u[1])
    return nothing
end

function derivatives!(dx, block::StateSpace, x, z, u, t)
    fill!(dx, 0)
    add_product!(dx, block.A, x)
    add_product!(dx, block.B, u[1])
    return nothing
end
