# Functions applied to signals. Outside a function's domain the result is NaN rather
# than an exception, because the solver may try such values and then step back.

guarded(func, inside) = x -> inside(x) ? func(x) : oftype(float(x), NaN)

const TRIGONOMETRY = Dict{String, Any}("sin" => sin, "cos" => cos, "tan" => tan,
    "asin" => guarded(asin, x -> abs(x) <= 1), "acos" => guarded(acos, x -> abs(x) <= 1),
    "atan" => atan, "atan2" => atan, "sinh" => sinh, "cosh" => cosh, "tanh" => tanh)

const MATH_FUNCTIONS = Dict{String, Any}("exp" => exp, "log" => guarded(log, >=(0)),
    "log10" => guarded(log10, >=(0)), "square" => abs2, "reciprocal" => inv, "sign" => sign,
    "floor" => floor, "ceil" => ceil, "round" => round)

function find_function(table, name)
    haskey(table, name) || throw(ArgumentError(
        "unknown function `$name`; use one of $(quoted_list(sort!(collect(keys(table))); limit = 20))"))
    return table[name]
end

"""
    Trigonometry(name = "sin"; size = ())

Applies `sin`, `cos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `sinh`, `cosh` or `tanh`
to every element. Angles are in radians.

Ports: input `in` and output `out`, of the given `size`. `"atan2"` has the inputs `y`
and `x` instead, and gives the angle of the point `(x, y)` in the right quadrant.
"""
struct Trigonometry{F, N} <: AbstractBlock
    f::F
    name::String
    size::Dims{N}

    function Trigonometry(name::AbstractString = "sin"; size::Dims{N} = ()) where {N}
        func = find_function(TRIGONOMETRY, name)
        return new{typeof(func), N}(func, name, size)
    end
end

function inports(block::Trigonometry)
    block.name == "atan2" ? (Port(:y; size = block.size), Port(:x; size = block.size)) :
    (Port(:in; size = block.size),)
end

"""
    MathFunction(name = "exp"; size = ())

Applies `exp`, `log`, `log10`, `square`, `reciprocal`, `sign`, `floor`, `ceil` or
`round` to every element. See also [`Trigonometry`](@ref), [`Abs`](@ref),
[`Sqrt`](@ref) and [`Formula`](@ref).

Ports: input `in` and output `out`, both of the given `size`.
"""
struct MathFunction{F, N} <: AbstractBlock
    f::F
    name::String
    size::Dims{N}

    function MathFunction(name::AbstractString = "exp"; size::Dims{N} = ()) where {N}
        func = find_function(MATH_FUNCTIONS, name)
        return new{typeof(func), N}(func, name, size)
    end
end

# These jump, so the solver must find out when.
function condition_count(block::MathFunction)
    block.name in ("sign", "floor", "ceil", "round") ? 2 * prod(block.size) : 0
end
function conditions!(on, block::MathFunction, x, z, u, t)
    isempty(on) && return nothing
    i = 0
    for value in u[1]
        on[i + 1], on[i + 2] = block.name == "sign" ? (value > 0, value < 0) :
                               (isodd(block.f(value)), false)
        i += 2
    end
    return nothing
end

"""
    Abs(; size = ())

The absolute value of every element.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct Abs{N} <: AbstractBlock
    size::Dims{N}
    Abs(; size::Dims{N} = ()) where {N} = new{N}(size)
end

condition_count(block::Abs) = prod(block.size)
function conditions!(on, ::Abs, x, z, u, t)
    (foreach(((k, value),) -> on[k] = value > 0, enumerate(u[1])); nothing)
end

"""
    Sqrt(; size = ())

The square root of every element, or `NaN` for a negative one.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct Sqrt{N} <: AbstractBlock
    size::Dims{N}
    Sqrt(; size::Dims{N} = ()) where {N} = new{N}(size)
end

const safe_sqrt = guarded(sqrt, >=(0))
the_function(block::Union{Trigonometry, MathFunction}) = block.f
the_function(::Abs) = abs
the_function(::Sqrt) = safe_sqrt

const ElementFunction = Union{Trigonometry, MathFunction, Abs, Sqrt}
inports(block::Union{MathFunction, Abs, Sqrt}) = (Port(:in; size = block.size),)
outports(block::ElementFunction) = (Port(:out; size = block.size),)
function outputs!(y, block::ElementFunction, x, z, u, t)
    (y[1] .= the_function(block).(u...); nothing)
end

"""
    MinMax(which = "min"; inputs = 2, size = ())

The smallest or largest of its inputs, element by element.

Ports: inputs `in1`, `in2`, … and output `out`, all of the given `size`.
"""
struct MinMax{M, N} <: AbstractBlock
    largest::Bool
    size::Dims{N}

    function MinMax(which::AbstractString = "min"; inputs::Integer = 2, size::Dims{N} = ()) where {N}
        which in ("min", "max") ||
            throw(ArgumentError("choose `min` or `max`; got `$which`"))
        inputs >= 1 || throw(ArgumentError("at least one input is needed"))
        return new{Int(inputs), N}(which == "max", size)
    end
end

inports(block::MinMax{M}) where {M} = numbered_ports(:in, ntuple(_ -> block.size, Val(M)))
outports(block::MinMax) = (Port(:out; size = block.size),)
function outputs!(y, block::MinMax{M}, x, z, u, t) where {M}
    y[1] .= u[1]
    for i in 2:M
        block.largest ? (y[1] .= max.(y[1], u[i])) : (y[1] .= min.(y[1], u[i]))
    end
    return nothing
end

"""
    DotProduct(n = 3)

The dot product of two `n`-element vectors.

Ports: inputs `in1` and `in2`, and the scalar output `out`.
"""
struct DotProduct <: AbstractBlock
    n::Int
    function DotProduct(count::Integer = 3)
        count >= 1 ? new(count) :
        throw(ArgumentError("a vector needs at least one element"))
    end
end

inports(block::DotProduct) = (Port(:in1; size = (block.n,)), Port(:in2; size = (block.n,)))
outports(::DotProduct) = (Port(:out),)
function outputs!(y, block::DotProduct, x, z, u, t)
    y[1][] = zero(eltype(y[1]))
    for k in 1:block.n
        y[1][] += u[1][k] * u[2][k]
    end
    return nothing
end

"""
    CrossProduct()

The cross product `in1 × in2` of two 3-vectors.

Ports: inputs `in1` and `in2`, and output `out`, all 3-vectors.
"""
struct CrossProduct <: AbstractBlock end

inports(::CrossProduct) = (Port(:in1; size = (3,)), Port(:in2; size = (3,)))
outports(::CrossProduct) = (Port(:out; size = (3,)),)
function outputs!(y, ::CrossProduct, x, z, u, t)
    left, right = u
    y[1][1] = left[2] * right[3] - left[3] * right[2]
    y[1][2] = left[3] * right[1] - left[1] * right[3]
    y[1][3] = left[1] * right[2] - left[2] * right[1]
    return nothing
end
