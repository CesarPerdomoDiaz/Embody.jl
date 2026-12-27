"""
    execution_order(model)

Names of the blocks in the order their outputs are computed: each block comes
after the blocks that its feedthrough inputs depend on. Blocks that are ready at
the same time keep the order they were added in. Subsystems are replaced by their blocks.

Throws an `ArgumentError` naming the blocks involved if there is an algebraic
loop, that is, a loop in which every output depends immediately on the next.
"""
function execution_order(model::Model)
    flat, _ = flatten(model)
    return flat.names[sorted_blocks(flat)]
end

# Execution order as block numbers.
function sorted_blocks(model::Model)
    order, loop = find_order(model)
    isempty(loop) || throw(ArgumentError(describe_loop(model, loop)))
    return order
end

# The execution order, and the blocks of one algebraic loop (empty if there is none).
function find_order(model::Model)
    count = length(model.blocks)
    needs = [feedthrough_sources(model, i) for i in 1:count]
    neededBy = [Int[] for _ in 1:count]
    for i in 1:count, j in needs[i]

        push!(neededBy[j], i)
    end

    waitingFor = length.(needs)
    ready = findall(==(0), waitingFor)  # kept sorted, so ties follow block number
    order = Int[]
    while !isempty(ready)
        j = popfirst!(ready)
        push!(order, j)
        for i in neededBy[j]
            waitingFor[i] -= 1
            waitingFor[i] == 0 && insert!(ready, searchsortedfirst(ready, i), i)
        end
    end
    return order, length(order) == count ? Int[] : find_loop(needs, waitingFor)
end

# Numbers of the blocks whose outputs block `i` needs before it can run.
function feedthrough_sources(model::Model, i)
    direct = feedthrough(model.blocks[i])
    found = Int[model.sources[(i, port)][1]
                for port in eachindex(direct)
                if direct[port] && haskey(model.sources, (i, port))]
    haskey(model.gates, i) && push!(found, model.gates[i])      # whether it runs at all
    return unique!(found)
end

# Every block still waiting needs another waiting block, so following those
# needs backwards must eventually return to a block already visited.
function find_loop(needs, waitingFor)
    path = [findfirst(>(0), waitingFor)]
    while true
        previous = needs[path[end]][findfirst(j -> waitingFor[j] > 0, needs[path[end]])]
        start = findfirst(==(previous), path)
        if start !== nothing
            loop = reverse(path[start:end])            # now in signal direction
            return circshift(loop, 1 - argmin(loop))   # begin at the first block added
        end
        push!(path, previous)
    end
end

function describe_loop(model::Model, loop)
    text = join(("`$(model.names[i])`" for i in [loop; loop[1]]), " → ")
    return "algebraic loop: $text. Each output depends immediately on the one before, " *
           "so none can be computed first. Rearrange the equations, or add a delay or lag to the loop"
end
