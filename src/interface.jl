# The contract between blocks and the engine: docs/design/001-engine.md, section 1.

"""
    AbstractBlock

Supertype of all blocks. A block is an immutable struct holding its parameters.

To write a block, extend the functions it needs: `inports`, `outports`,
`feedthrough`, `sample_time`, `initial_continuous`, `initial_discrete`,
`switch_times`, `outputs!`, `derivatives!` and `update!`. They are not exported, so extend them
as `JuliaLink.outputs!(...) = ...`. Use [`check_block`](@ref) to test the result.
"""
abstract type AbstractBlock end

"""
    Port(name; size = (), unit = "", frame = "")

An input or output of a block. `size` is `()` for a scalar, `(3,)` for a
3-vector, `(3, 3)` for a matrix. An empty `unit` or `frame` means undeclared.
"""
struct Port{N}
    name::Symbol
    size::Dims{N}
    unit::String
    frame::String

    function Port(name::Symbol; size::Dims{N} = (), unit = "", frame = "") where {N}
        N <= 2 || throw(ArgumentError(
            "port `$name` has $N dimensions; signals are scalars, vectors or matrices"))
        all(>(0), size) || throw(ArgumentError(
            "port `$name` has size $size; every dimension must be at least 1"))
        return new{N}(name, size, unit, frame)
    end
end

describe_size(::Tuple{}) = "scalar"
describe_size(s::Dims{1}) = "$(s[1])-element vector"
describe_size(s::Dims) = "$(join(s, '×')) matrix"

abstract type SampleTime end

"Sample time of a block that is evaluated continuously."
struct Continuous <: SampleTime end

"""
    Periodic(period)

Sample time of a block that runs every `period` seconds. The period is stored as
an exact fraction, so `Periodic(0.01)` means exactly `1//100`.
"""
struct Periodic <: SampleTime
    period::Rational{Int}

    function Periodic(period::Real)
        isfinite(period) && period > 0 || throw(ArgumentError(
            "sample period must be positive and finite, got $period"))
        exact = period isa AbstractFloat ? rationalize(Int, period) : Rational{Int}(period)
        exact > 0 || throw(ArgumentError("sample period $period is too small"))
        return new(exact)
    end
end

"Input ports of a block, as a tuple of [`Port`](@ref)."
inports(::AbstractBlock) = ()

"Output ports of a block, as a tuple of [`Port`](@ref)."
outports(::AbstractBlock) = ()

"""
For each input, whether any output depends on it immediately. `outputs!` must not
read an input marked `false`. The default, `true` for all, is always safe.
"""
feedthrough(b::AbstractBlock) = map(_ -> true, inports(b))

"When a block runs: [`Continuous`](@ref) or [`Periodic`](@ref)."
sample_time(::AbstractBlock) = Continuous()

"Starting continuous state, as a vector."
initial_continuous(::AbstractBlock) = Float64[]

"Starting discrete state, as a vector."
initial_discrete(::AbstractBlock) = Float64[]

"""
Times, in seconds, at which the outputs jump or change formula, as a tuple. The
solver stops at each one, so that the change happens exactly on time.
"""
switch_times(::AbstractBlock) = ()

"""
    outputs!(y, block, x, z, u, t)

Write the outputs. `y` and `u` hold one array per port; a scalar port is a
zero-dimensional array, read and written as `u[1][]`. `x` and `z` are the
continuous and discrete states. Must have no side effects.
"""
outputs!(y, ::AbstractBlock, x, z, u, t) = nothing

"""
    derivatives!(dx, block, x, z, u, t)

Write the rate of change of the continuous state. Must have no side effects.
"""
derivatives!(dx, ::AbstractBlock, x, z, u, t) = nothing

"""
    update!(znext, block, x, z, u, t)

Write the next discrete state. Keeps the current one by default.
"""
update!(znext, ::AbstractBlock, x, z, u, t) = (copyto!(znext, z); nothing)
