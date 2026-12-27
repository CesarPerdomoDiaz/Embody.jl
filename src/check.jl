# Stands in for an input that `outputs!` promised not to read.
struct UnreadableInput{N} <: AbstractArray{Float64, N}
    port::Port{N}
    block::String
end

Base.size(input::UnreadableInput) = input.port.size
function Base.getindex(input::UnreadableInput, ::Int...)
    throw(ArgumentError(
        "$(input.block): `outputs!` reads input `$(input.port.name)`, but `feedthrough` says it does not"))
end

function block_problem(block::AbstractBlock, msg)
    throw(ArgumentError("$(nameof(typeof(block))): $msg"))
end

# Checks what a block declares, without running its behaviour.
function check_structure(block::AbstractBlock)
    ins, outs = inports(block), outports(block)
    for (kind, ports) in (("input", ins), ("output", outs))
        ports isa Tuple{Vararg{Port}} ||
            block_problem(block, "$kind ports must be a tuple of `Port`")
        allunique(map(port -> port.name, ports)) ||
            block_problem(block, "$kind port names must be unique")
    end

    direct = feedthrough(block)
    direct isa Tuple{Vararg{Bool}} && length(direct) == length(ins) ||
        block_problem(block, "`feedthrough` must be a tuple with one Bool per input")

    x, z = initial_continuous(block), initial_discrete(block)
    x isa AbstractVector ||
        block_problem(block, "`initial_continuous` must return a vector")
    z isa AbstractVector || block_problem(block, "`initial_discrete` must return a vector")

    all(t -> t isa Real && isfinite(t), switch_times(block)) ||
        block_problem(block, "`switch_times` must be finite numbers")

    rate = sample_time(block)
    rate isa SampleTime ||
        block_problem(block, "`sample_time` must be `Continuous()`, `Periodic(period)` or `Triggered()`")
    rate isa Continuous || isempty(x) ||
        block_problem(block, "a sampled block cannot have continuous states")
    return nothing
end

"""
    check_block(block)

Check that `block` follows the block interface, and return `true`. Throws an
`ArgumentError` describing the first problem found. Intended for block tests.

The functions are called once, at the initial state with all inputs zero, so
problems that appear only under other conditions are not detected.
"""
function check_block(block::AbstractBlock)
    check_structure(block)
    ins, x, z = inports(block), initial_continuous(block), initial_discrete(block)
    u = map(port -> zeros(port.size), ins)
    guarded = map(ins, u, feedthrough(block)) do port, input, reads
        reads ? input : UnreadableInput(port, string(nameof(typeof(block))))
    end
    start!(x, z, block, guarded, 0.0)
    outputs!(map(port -> zeros(port.size), outports(block)), block, x, z, guarded, 0.0)
    on = fill(false, condition_count(block))
    conditions!(on, block, x, z, u, 0.0)
    foreach(k -> event!(copy(x), block, k, on[k], z, u, 0.0), eachindex(on))
    derivatives!(zero(x), block, x, z, u, 0.0)
    update!(zero(z), block, x, z, u, 0.0)
    sample_time(block) isa Continuous && accept!(z, block, x, u, 0.0)
    return true
end
