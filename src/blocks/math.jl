function numbered_ports(name, sizes)
    ntuple(i -> Port(Symbol(name, i); size = sizes[i]), length(sizes))
end

# Turns "+-" into (true, false): whether each character is `yes` rather than `no`.
function parse_signs(what, text, yes, no)
    !isempty(text) && all(in((yes, no)), text) || throw(ArgumentError(
        "$what needs one `$yes` or `$no` per input, such as \"$yes$no\"; got $(repr(text))"))
    return Tuple(c == yes for c in text)
end

"""
    Sum(signs = "++"; size = ())

Adds or subtracts its inputs, element by element. `signs` has one `+` or `-` per
input: `Sum("+-")` outputs `in1 - in2`, the usual way to compute a control error.

Ports: inputs `in1`, `in2`, … and output `out`, all of the given `size`.
"""
struct Sum{M, N} <: AbstractBlock
    plus::NTuple{M, Bool}
    size::Dims{N}

    function Sum(signs::AbstractString = "++"; size::Dims{N} = ()) where {N}
        plus = parse_signs("Sum", signs, '+', '-')
        return new{length(plus), N}(plus, size)
    end
end

inports(b::Sum) = numbered_ports(:in, map(_ -> b.size, b.plus))
outports(b::Sum) = (Port(:out; size = b.size),)

function outputs!(y, b::Sum, x, z, u, t)
    fill!(y[1], 0)
    for i in eachindex(b.plus)
        if b.plus[i]
            y[1] .+= u[i]
        else
            y[1] .-= u[i]
        end
    end
    return nothing
end

"""
    Product(operations = "**"; size = ())

Multiplies or divides its inputs, element by element. `operations` has one `*` or
`/` per input: `Product("*/")` outputs `in1 / in2`. For a matrix product with a
constant matrix, use [`Gain`](@ref).

Dividing by zero gives `Inf` or `NaN`, as usual in Julia.

Ports: inputs `in1`, `in2`, … and output `out`, all of the given `size`.
"""
struct Product{M, N} <: AbstractBlock
    multiply::NTuple{M, Bool}
    size::Dims{N}

    function Product(operations::AbstractString = "**"; size::Dims{N} = ()) where {N}
        multiply = parse_signs("Product", operations, '*', '/')
        return new{length(multiply), N}(multiply, size)
    end
end

inports(b::Product) = numbered_ports(:in, map(_ -> b.size, b.multiply))
outports(b::Product) = (Port(:out; size = b.size),)

function outputs!(y, b::Product, x, z, u, t)
    fill!(y[1], 1)
    for i in eachindex(b.multiply)
        if b.multiply[i]
            y[1] .*= u[i]
        else
            y[1] ./= u[i]
        end
    end
    return nothing
end

"""
    Saturation(lower, upper; size = ())

Limits every element of its input to the range from `lower` to `upper`. Use `-Inf`
or `Inf` for no limit on one side.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct Saturation{L <: Real, U <: Real, N} <: AbstractBlock
    lower::L
    upper::U
    size::Dims{N}

    function Saturation(lower::Real, upper::Real; size::Dims{N} = ()) where {N}
        lower <= upper || throw(ArgumentError(
            "the lower limit must not exceed the upper limit; got $lower and $upper"))
        l, h = parameter(lower), parameter(upper)
        return new{typeof(l), typeof(h), N}(l, h, size)
    end
end

inports(b::Saturation) = (Port(:in; size = b.size),)
outports(b::Saturation) = (Port(:out; size = b.size),)

outputs!(y, b::Saturation, x, z, u, t) = (y[1] .= clamp.(u[1], b.lower, b.upper); nothing)

condition_count(b::Saturation) = 2 * prod(b.size)
conditions!(on, b::Saturation, x, z, u, t) = outside!(on, u[1], b.lower, b.upper)

# Whether each element is below or above its limits.
function outside!(on, values, lower, upper)
    for k in eachindex(values)
        i = LinearIndices(values)[k]
        on[2i - 1], on[2i] = values[k] < lower, values[k] > upper
    end
end
