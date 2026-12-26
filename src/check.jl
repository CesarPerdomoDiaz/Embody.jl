# Stands in for an input that `outputs!` promised not to read.
struct UnreadableInput{N} <: AbstractArray{Float64, N}
    port::Port{N}
    block::String
end

Base.size(a::UnreadableInput) = a.port.size
function Base.getindex(a::UnreadableInput, ::Int...)
    throw(ArgumentError(
        "$(a.block): `outputs!` reads input `$(a.port.name)`, but `feedthrough` says it does not"))
end

block_problem(b::AbstractBlock, msg) = throw(ArgumentError("$(nameof(typeof(b))): $msg"))

# Checks what a block declares, without running its behaviour.
function check_structure(b::AbstractBlock)
    ins, outs = inports(b), outports(b)
    for (kind, ports) in (("input", ins), ("output", outs))
        ports isa Tuple{Vararg{Port}} ||
            block_problem(b, "$kind ports must be a tuple of `Port`")
        allunique(map(p -> p.name, ports)) ||
            block_problem(b, "$kind port names must be unique")
    end

    ft = feedthrough(b)
    ft isa Tuple{Vararg{Bool}} && length(ft) == length(ins) ||
        block_problem(b, "`feedthrough` must be a tuple with one Bool per input")

    x, z = initial_continuous(b), initial_discrete(b)
    x isa AbstractVector || block_problem(b, "`initial_continuous` must return a vector")
    z isa AbstractVector || block_problem(b, "`initial_discrete` must return a vector")

    all(t -> t isa Real && isfinite(t), switch_times(b)) ||
        block_problem(b, "`switch_times` must be finite numbers")

    st = sample_time(b)
    st isa SampleTime ||
        block_problem(b, "`sample_time` must be `Continuous()`, `Periodic(period)` or `Triggered()`")
    st isa Continuous || isempty(x) ||
        block_problem(b, "a sampled block cannot have continuous states")
    return nothing
end

"""
    check_block(block)

Check that `block` follows the block interface, and return `true`. Throws an
`ArgumentError` describing the first problem found. Intended for block tests.

The functions are called once, at the initial state with all inputs zero, so
problems that appear only under other conditions are not detected.
"""
function check_block(b::AbstractBlock)
    check_structure(b)
    ins, x, z = inports(b), initial_continuous(b), initial_discrete(b)
    u = map(p -> zeros(p.size), ins)
    guarded = map(ins, u, feedthrough(b)) do p, a, reads
        reads ? a : UnreadableInput(p, string(nameof(typeof(b))))
    end
    start!(x, z, b, guarded, 0.0)
    outputs!(map(p -> zeros(p.size), outports(b)), b, x, z, guarded, 0.0)
    on = fill(false, condition_count(b))
    conditions!(on, b, x, z, u, 0.0)
    foreach(k -> event!(copy(x), b, k, on[k], z, u, 0.0), eachindex(on))
    derivatives!(zero(x), b, x, z, u, 0.0)
    update!(zero(z), b, x, z, u, 0.0)
    sample_time(b) isa Continuous && accept!(z, b, x, u, 0.0)
    return true
end
