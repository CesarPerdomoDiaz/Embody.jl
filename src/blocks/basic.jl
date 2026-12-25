# Parameters are stored as floating point, and arrays are copied so that later
# changes to the caller's array cannot alter the block.
parameter(v::Real) = float(v)
parameter(v::AbstractArray{<:Real}) = float.(v)

"""
    Constant(value)

Outputs `value`, a scalar, vector or matrix.

Ports: output `out`, the size of `value`.
"""
struct Constant{V} <: AbstractBlock
    value::V

    function Constant(value::Union{Real,AbstractArray{<:Real}})
        v = parameter(value)
        return new{typeof(v)}(v)
    end
end

outports(b::Constant) = (Port(:out; size = size(b.value)),)

outputs!(y, b::Constant, x, z, u, t) = (y[1] .= b.value; nothing)

"""
    Gain(k; size = ())
    Gain(K; size = (n,))

Multiplies its input by a constant.

- A scalar `k` multiplies every element of an input of the given `size`.
- An `m × n` matrix `K` gives the matrix product `K * u`. The input is an
  `n`-element vector unless `size = (n, p)` makes it a matrix.

To scale each element of a vector differently, use a diagonal matrix:
`Gain(Diagonal([1, 2, 3]))`, with `Diagonal` from `LinearAlgebra`.

Ports: input `in` and output `out`.
"""
struct Gain{K,N} <: AbstractBlock
    k::K
    insize::Dims{N}
    outsize::Dims{N}

    function Gain(k::Real; size::Dims{N} = ()) where {N}
        v = parameter(k)
        return new{typeof(v),N}(v, size, size)
    end

    function Gain(k::AbstractMatrix{<:Real}; size::Dims{N} = (Base.size(k, 2),)) where {N}
        rows, columns = Base.size(k)
        N in (1, 2) && size[1] == columns || throw(ArgumentError(
            "a $(describe_size((rows, columns))) gain cannot multiply a " *
            "$(describe_size(size)) input; the input needs $columns row(s)"))
        v = parameter(k)
        return new{typeof(v),N}(v, size, (rows, Base.tail(size)...))
    end
end

Gain(::AbstractVector; kw...) = throw(ArgumentError(
    "a gain must be a scalar or a matrix; to scale each element of a vector, use `Gain(Diagonal(k))`"))

inports(b::Gain) = (Port(:in; size = b.insize),)
outports(b::Gain) = (Port(:out; size = b.outsize),)

outputs!(y, b::Gain{<:Real}, x, z, u, t) = (y[1] .= b.k .* u[1]; nothing)
outputs!(y, b::Gain{<:AbstractMatrix}, x, z, u, t) = (mul!(y[1], b.k, u[1]); nothing)

"""
    Integrator(x0 = 0.0)

Integrates its input over time, element by element, starting from `x0`.

Ports: input `in` and output `out`, both the size of `x0`.
"""
struct Integrator{V} <: AbstractBlock
    x0::V

    function Integrator(x0::Union{Real,AbstractArray{<:Real}} = 0.0)
        v = parameter(x0)
        return new{typeof(v)}(v)
    end
end

inports(b::Integrator) = (Port(:in; size = size(b.x0)),)
outports(b::Integrator) = (Port(:out; size = size(b.x0)),)
feedthrough(::Integrator) = (false,)
initial_continuous(b::Integrator) = [v for v in vec(collect(b.x0))]

outputs!(y, ::Integrator, x, z, u, t) = (copyto!(y[1], x); nothing)
derivatives!(dx, ::Integrator, x, z, u, t) = (copyto!(dx, u[1]); nothing)

"""
    Step(; time = 1.0, before = 0.0, after = 1.0)

Outputs `before` until `time` seconds, then `after`. Both can be scalars,
vectors or matrices, and must have the same size.

Ports: output `out`, the size of `before`.
"""
struct Step{V,W} <: AbstractBlock
    time::Float64
    before::V
    after::W

    function Step(; time::Real = 1.0, before::Union{Real,AbstractArray{<:Real}} = 0.0,
            after::Union{Real,AbstractArray{<:Real}} = 1.0)
        isfinite(time) || throw(ArgumentError("step time must be finite, got $time"))
        size(before) == size(after) || throw(ArgumentError(
            "`before` and `after` have different sizes, $(size(before)) and $(size(after))"))
        v, w = parameter(before), parameter(after)
        return new{typeof(v),typeof(w)}(time, v, w)
    end
end

outports(b::Step) = (Port(:out; size = size(b.before)),)
switch_times(b::Step) = (b.time,)

function outputs!(y, b::Step, x, z, u, t)
    if t < b.time
        y[1] .= b.before
    else
        y[1] .= b.after
    end
    return nothing
end

"""
    Sine(; amplitude = 1.0, frequency = 1.0, phase = 0.0, bias = 0.0)

Outputs `amplitude * sin(frequency * t + phase) + bias`. The frequency is in
radians per second (use `2π * f` for `f` in hertz) and the phase in radians.

Ports: output `out`, a scalar.
"""
struct Sine{T<:Real} <: AbstractBlock
    amplitude::T
    frequency::T
    phase::T
    bias::T

    function Sine(; amplitude::Real = 1.0, frequency::Real = 1.0, phase::Real = 0.0,
            bias::Real = 0.0)
        values = promote(map(parameter, (amplitude, frequency, phase, bias))...)
        return new{eltype(values)}(values...)
    end
end

outports(::Sine) = (Port(:out),)

function outputs!(y, b::Sine, x, z, u, t)
    y[1][] = b.amplitude * sin(b.frequency * t + b.phase) + b.bias
    return nothing
end

"""
    Scope(; size = ())

Marks a signal to look at. Read it from a result as `result["name.in"]`.
Every signal is recorded, so a scope is a convenience, not a requirement.

Ports: input `in`, of the given `size`.
"""
struct Scope{N} <: AbstractBlock
    size::Dims{N}

    Scope(; size::Dims{N} = ()) where {N} = new{N}(size)
end

inports(b::Scope) = (Port(:in; size = b.size),)
