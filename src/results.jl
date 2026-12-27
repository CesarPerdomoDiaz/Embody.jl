"""
    SimulationResult

Signals recorded by [`simulate`](@ref). `result.time` holds the times and
`result["block.port"]` the values: a vector for a scalar signal, otherwise an
array whose first dimension is time. The port can be left out if there is only one, so
`result["speed"]` is the signal of an `Outport` named `speed`. A signal with a name of its
own, given in the editor or with [`name_signal!`](@ref), is found by that too.

Where a signal jumps, the time appears twice, with the values before and after.
"""
struct SimulationResult
    time::Vector{Float64}
    values::Matrix{Float64}         # signal storage × time
    slots::Dict{String, SignalSlot}
    names::Dict{String, String}      # a name given to a signal => its key in `slots`
    final::Any                       # the `SimulationState` at the end, if known
end
function SimulationResult(time, values, slots, names)
    SimulationResult(time, values, slots, names, nothing)
end
function SimulationResult(time, values, slots)
    SimulationResult(time, values, slots, Dict{String, String}())
end

Base.keys(runner::SimulationResult) = sort!(collect(keys(runner.slots)))
function Base.show(io::IO, runner::SimulationResult)
    print(io, "SimulationResult with ",
        length(runner.time), " time points from ", first(runner.time), " to ", last(runner.time), " s")
end
function Base.show(io::IO, ::MIME"text/plain", runner::SimulationResult)
    title = "Simulation result: $(counted(length(runner.time), "time point")) from " *
            "$(neat(first(runner.time))) to $(neat(last(runner.time))) s"
    # An input has the same values as the output it is connected to, so list them together.
    groups = Dict{UnitRange{Int}, Vector{String}}()
    foreach(name -> push!(get!(groups, runner.slots[name].range, String[]), name), keys(runner))
    for (name, key) in runner.names
        # With `save`, the signal it names may not have been kept.
        haskey(runner.slots, key) && push!(groups[runner.slots[key].range], name)
    end
    function row(range, names)
        k = something(findfirst(endswith(".out"), names), 1)
        size, values = runner.slots[names[k]].size, view(runner.values, range, :)
        others = filter(!=(names[k]), unique(names))
        sort!(others; by = name -> !haskey(runner.names, name))      # names given by the user first
        return [
            names[k], join(first(others, 3), ", ") * (length(others) > 3 ? ", ..." : ""),
            size == () ? "" : describe_size(size), neat(minimum(values)),
            neat(maximum(values)), size == () ? neat(values[end]) : ""]
    end
    rows = sort!([row(range, names) for (range, names) in groups]; by = first)
    lines = table_lines(["Signal", "Also called", "Size", "Smallest", "Largest", "Final"],
        rows; right = 4:6, most = most_rows(io))
    isempty(rows) || push!(lines, "",
        "  Get the values with result[$(repr(rows[1][1]))], and the times with result.time")
    print_lines(io, [title; ""; lines])
end

function Base.getindex(runner::SimulationResult, name::AbstractString)
    slot = signal_slot(runner, name)
    return reshape(permutedims(runner.values[slot.range, :]), length(runner.time), slot.size...)
end

"""
    save_csv(path, result, names = keys(result))

Write signals from a [`SimulationResult`](@ref) to a CSV file, replacing any file
already there: one row per time, and one column per number, such as `x.out[2]`.
"""
function save_csv(path::AbstractString, runner::SimulationResult, names = keys(runner))
    columns, headings = Vector{Float64}[], String[]
    for name in names
        values = reshape(runner[name], length(runner.time), :)
        shape = signal_slot(runner, name).size
        for (k, index) in enumerate(CartesianIndices(shape))
            push!(columns, values[:, k])
            push!(headings, isempty(shape) ? name : "$name[$(join(Tuple(index), ';'))]")
        end
    end
    open(path, "w") do io
        println(io, join(["time"; headings], ","))
        for k in eachindex(runner.time)
            println(io, join([runner.time[k]; [column[k] for column in columns]], ","))
        end
    end
    return nothing
end
