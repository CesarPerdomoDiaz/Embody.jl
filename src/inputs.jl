# Driving the Inport blocks of the top diagram with data: `simulate(m; inputs = ...)`.

# Takes the place of an Inport for one run.
struct DataInput{N} <: AbstractBlock
    size::Dims{N}
    times::Vector{Float64}
    values::Matrix{Float64}         # elements × times
    interpolate::Bool
end
outports(b::DataInput) = (Port(:out; size = b.size),)

# A time given twice is a jump. Without interpolation, there is one at every time.
function switch_times(b::DataInput)
    b.interpolate ?
    [b.times[k] for k in 2:length(b.times) if b.times[k] == b.times[k - 1]] : b.times
end

function outputs!(y, b::DataInput, x, z, u, t)
    k = searchsortedlast(b.times, t)
    n = length(b.times)
    if k == 0 || k == n || !b.interpolate
        copyto!(y[1], view(b.values, :, clamp(k, 1, n)))
    else
        share = (t - b.times[k]) / (b.times[k + 1] - b.times[k])
        for i in eachindex(IndexLinear(), y[1])
            y[1][i] = b.values[i, k] + share * (b.values[i, k + 1] - b.values[i, k])
        end
    end
end

struct FunctionInput{N, F} <: AbstractBlock
    size::Dims{N}
    f::F
end
outports(b::FunctionInput) = (Port(:out; size = b.size),)
outputs!(y, b::FunctionInput, x, z, u, t) = (y[1] .= b.f(t); nothing)

function data_input(name, size, times, values, interpolate)
    fail(message) = throw(ArgumentError("input `$name`: $message"))
    times isa AbstractVector{<:Real} && !isempty(times) && all(isfinite, times) &&
    issorted(times) ||
        fail("the times must be finite numbers in increasing order")
    any(k -> times[k] == times[k - 2], 3:length(times)) &&
        fail("a time can appear at most twice, for a jump")
    n = prod(size)
    values isa AbstractVecOrMat{<:Real} && Base.size(values, 1) == length(times) &&
    Base.size(values, 2) == n || fail(
        "expected one row of $n value(s) for each of the $(length(times)) times; got an array of size $(Base.size(values))")
    all(isfinite, values) || fail("a value is not finite")
    return DataInput(size, Vector{Float64}(times),
        permutedims(Matrix{Float64}(reshape(values, length(times), n))), interpolate)
end

function input_block(name, size, data, interpolate)
    if data isa Function
        value = data(0.0)
        value isa Union{Real, AbstractArray{<:Real}} && Base.size(value) == size ||
            throw(ArgumentError(
                "input `$name`: the function must return a $(describe_size(size))"))
        return FunctionInput(size, data)
    elseif data isa Tuple{Any, Any}
        return data_input(name, size, data[1], data[2], interpolate)
    elseif data isa Union{Real, AbstractArray{<:Real}} && Base.size(data) == size
        return data_input(name, size, [0.0], reshape([data...], 1, :), interpolate)      # constant
    elseif data isa AbstractMatrix{<:Real} && Base.size(data, 2) == 1 + prod(size)
        return data_input(name, size, data[:, 1], data[:, 2:end], interpolate)
    end
    throw(ArgumentError("input `$name`: give (times, values), a matrix whose first column is time, " *
                        "a function of time, or a constant $(describe_size(size))"))
end

"Replace Inport blocks by data. Returns the new model and the names of the blocks replaced."
function connect_inputs(m::Model, inputs, interpolate)
    ports = [k for (k, b) in enumerate(m.blocks) if b isa Inport]
    isempty(ports) &&
        throw(ArgumentError("the model has no `Inport` in its top diagram to give `inputs` to"))
    sizes = [m.blocks[k].size for k in ports]
    if inputs isa Tuple{AbstractVector, AbstractVecOrMat}
        inputs = hcat(inputs...)
    end
    given = Pair{String, Any}[]
    if inputs isa AbstractMatrix{<:Real}
        # Time, then the inputs in the order of their blocks.
        total = sum(prod, sizes)
        Base.size(inputs, 2) == 1 + total ||
            throw(ArgumentError("`inputs` needs $(1 + total) columns, for time and " *
                                "$(quoted_list(m.names[ports])); it has $(Base.size(inputs, 2))"))
        from = 1
        for (k, size) in zip(ports, sizes)
            push!(given, m.names[k] => (inputs[:, 1], inputs[:, from .+ (1:prod(size))]))
            from += prod(size)
        end
    else
        list = inputs isa Pair ? [inputs] :
               inputs isa Union{AbstractDict, NamedTuple} ? pairs(inputs) : inputs
        all(x -> x isa Pair, list isa Union{AbstractDict, Base.Pairs} ? collect(list) :
                             list) || throw(ArgumentError(
            "`inputs` must be pairs such as \"elevator\" => (t, u), or a matrix whose first column is time"))
        append!(given, String(chopsuffix(string(name), ".out")) => data
        for (name, data) in list)
    end
    allunique(first.(given)) || throw(ArgumentError("an input is given twice"))
    m = copy(m)
    for (name, data) in given
        k = get(m.numbers, name, 0)
        k in ports ||
            throw(ArgumentError("there is no `Inport` named `$name` in the top diagram; it has $(quoted_list(m.names[ports]))"))
        m.blocks[k] = input_block(name, m.blocks[k].size, data, interpolate)
    end
    return m, first.(given)
end

# Times where the slope of an input changes. The solver should not step across them.
function input_times(m::Model)
    sort!(unique!(reduce(vcat, (b.times for b in m.blocks if b isa DataInput); init = Float64[])))
end
