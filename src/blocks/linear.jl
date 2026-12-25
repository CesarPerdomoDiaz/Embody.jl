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
struct TransferFunction{T<:Real} <: AbstractBlock
    num::Vector{T}
    den::Vector{T}
    # x₁' = u - Σ aₖxₖ, xₖ' = xₖ₋₁ and y = Σ cₖxₖ + du
    a::Vector{T}
    c::Vector{T}
    d::T

    function TransferFunction(num::Union{Real,AbstractVector{<:Real}},
            den::Union{Real,AbstractVector{<:Real}})
        n, m = map(p -> vec(collect(float.(p))), (num, den))
        (isempty(n) || isempty(m)) && throw(ArgumentError("a polynomial needs at least one coefficient"))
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
        dx[k] = x[k-1]
    end
    return nothing
end
