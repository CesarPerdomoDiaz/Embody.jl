# Truth is carried by ordinary signals: 1 for true and 0 for false. As an input,
# anything other than 0 counts as true.

const COMPARISONS = Dict{String, Any}(
    "==" => ==, "!=" => !=, "<" => <, "<=" => <=, ">" => >, ">=" => >=)

"""
    Compare(operator = ">"; size = ())

Compares its inputs element by element with `==`, `!=`, `<`, `<=`, `>` or `>=`, and
outputs 1 where `in1 operator in2` is true and 0 elsewhere.

Ports: inputs `in1` and `in2`, and output `out`, all of the given `size`.
"""
struct Compare{F, N} <: AbstractBlock
    f::F
    operator::String
    size::Dims{N}

    function Compare(operator::AbstractString = ">"; size::Dims{N} = ()) where {N}
        func = find_function(COMPARISONS, operator)
        return new{typeof(func), N}(func, operator, size)
    end
end

inports(block::Compare) = (Port(:in1; size = block.size), Port(:in2; size = block.size))
outports(block::Compare) = (Port(:out; size = block.size),)
outputs!(y, block::Compare, x, z, u, t) = (y[1] .= block.f.(u[1], u[2]); nothing)

condition_count(block::Compare) = prod(block.size)
function conditions!(on, block::Compare, x, z, u, t)
    (foreach(((k, value),) -> on[k] = block.f(value...), enumerate(zip(u[1], u[2])));
        nothing)
end

"""
    Logic(operator = "and"; inputs = 2)

Combines truth values with `and`, `or`, `xor`, `nand`, `nor` or `not`, and outputs 1
or 0. `xor` is true for an odd number of true inputs. `not` has one input.

Ports: inputs `in1`, `in2`, … and output `out`, all scalars.
"""
struct Logic{M} <: AbstractBlock
    operator::Symbol

    function Logic(operator::AbstractString = "and"; inputs::Integer = 2)
        operator in LOGIC ||
            throw(ArgumentError("unknown operator `$operator`; use one of $(quoted_list(LOGIC))"))
        inputs >= 1 || throw(ArgumentError("at least one input is needed"))
        return new{operator == "not" ? 1 : Int(inputs)}(Symbol(operator))
    end
end

const LOGIC = ["and", "or", "not", "xor", "nand", "nor"]

inports(::Logic{M}) where {M} = numbered_ports(:in, ntuple(_ -> (), Val(M)))
outports(::Logic) = (Port(:out),)

function decide(block::Logic, u)
    count = sum(value -> Int(!iszero(value[])), u)
    block.operator === :and && return count == length(u)
    block.operator === :nand && return count < length(u)
    block.operator === :or && return count > 0
    block.operator === :xor && return isodd(count)
    return count == 0     # nor, and not
end

outputs!(y, block::Logic, x, z, u, t) = (y[1][] = decide(block, u); nothing)
condition_count(::Logic) = 1
conditions!(on, block::Logic, x, z, u, t) = (on[1] = decide(block, u); nothing)

"""
    Switch(threshold = 0.5; size = ())

Passes on `in1` while `control` is at least `threshold`, and `in2` otherwise. The
default threshold suits a truth value from [`Compare`](@ref) or [`Logic`](@ref).

Ports: inputs `in1`, `control` (a scalar) and `in2`, and output `out`.
"""
struct Switch{N} <: AbstractBlock
    threshold::Float64
    size::Dims{N}
    Switch(threshold::Real = 0.5; size::Dims{N} = ()) where {N} = new{N}(threshold, size)
end

function inports(block::Switch)
    (Port(:in1; size = block.size), Port(:control), Port(:in2; size = block.size))
end
outports(block::Switch) = (Port(:out; size = block.size),)
function outputs!(y, block::Switch, x, z, u, t)
    (copyto!(y[1], u[2][] >= block.threshold ? u[1] : u[3]); nothing)
end
condition_count(::Switch) = 1
conditions!(on, block::Switch, x, z, u, t) = (on[1] = u[2][] >= block.threshold; nothing)

"""
    DeadZone(lower, upper; size = ())

Outputs 0 while the input is between `lower` and `upper`, and beyond them the
distance to the nearer limit.

Ports: input `in` and output `out`, both of the given `size`.
"""
struct DeadZone{N} <: AbstractBlock
    lower::Float64
    upper::Float64
    size::Dims{N}

    function DeadZone(lower::Real, upper::Real; size::Dims{N} = ()) where {N}
        lower <= upper || throw(ArgumentError(
            "the lower limit must not exceed the upper limit; got $lower and $upper"))
        return new{N}(lower, upper, size)
    end
end

inports(block::DeadZone) = (Port(:in; size = block.size),)
outports(block::DeadZone) = (Port(:out; size = block.size),)
function outputs!(y, block::DeadZone, x, z, u, t)
    (y[1] .= u[1] .- clamp.(u[1], block.lower, block.upper); nothing)
end
condition_count(block::DeadZone) = 2 * prod(block.size)
conditions!(on, block::DeadZone, x, z, u, t) = outside!(on, u[1], block.lower, block.upper)
