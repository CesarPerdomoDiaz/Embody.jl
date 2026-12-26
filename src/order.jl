"""
    execution_order(model)

Names of the blocks in the order their outputs are computed: each block comes
after the blocks that its feedthrough inputs depend on. Blocks that are ready at
the same time keep the order they were added in. Subsystems are replaced by their blocks.

Throws an `ArgumentError` naming the blocks involved if there is an algebraic
loop, that is, a loop in which every output depends immediately on the next.
"""
function execution_order(m::Model)
    flat, _ = flatten(m)
    return flat.names[sorted_blocks(flat)]
end

# Execution order as block numbers.
function sorted_blocks(m::Model)
    order, loop = find_order(m)
    isempty(loop) || throw(ArgumentError(describe_loop(m, loop)))
    return order
end

# The execution order, and the blocks of one algebraic loop (empty if there is none).
function find_order(m::Model)
    n = length(m.blocks)
    needs = [feedthrough_sources(m, i) for i in 1:n]
    needed_by = [Int[] for _ in 1:n]
    for i in 1:n, j in needs[i]

        push!(needed_by[j], i)
    end

    waiting_for = length.(needs)
    ready = findall(==(0), waiting_for)  # kept sorted, so ties follow block number
    order = Int[]
    while !isempty(ready)
        j = popfirst!(ready)
        push!(order, j)
        for i in needed_by[j]
            waiting_for[i] -= 1
            waiting_for[i] == 0 && insert!(ready, searchsortedfirst(ready, i), i)
        end
    end
    return order, length(order) == n ? Int[] : find_loop(needs, waiting_for)
end

# Numbers of the blocks whose outputs block `i` needs before it can run.
function feedthrough_sources(m::Model, i)
    ft = feedthrough(m.blocks[i])
    found = Int[m.sources[(i, p)][1]
                for p in eachindex(ft) if ft[p] && haskey(m.sources, (i, p))]
    haskey(m.gates, i) && push!(found, m.gates[i])      # whether it runs at all
    return unique!(found)
end

# Every block still waiting needs another waiting block, so following those
# needs backwards must eventually return to a block already visited.
function find_loop(needs, waiting_for)
    path = [findfirst(>(0), waiting_for)]
    while true
        previous = needs[path[end]][findfirst(j -> waiting_for[j] > 0, needs[path[end]])]
        start = findfirst(==(previous), path)
        if start !== nothing
            loop = reverse(path[start:end])            # now in signal direction
            return circshift(loop, 1 - argmin(loop))   # begin at the first block added
        end
        push!(path, previous)
    end
end

function describe_loop(m::Model, loop)
    text = join(("`$(m.names[i])`" for i in [loop; loop[1]]), " → ")
    return "algebraic loop: $text. Each output depends immediately on the one before, " *
           "so none can be computed first. Rearrange the equations, or add a delay or lag to the loop"
end
