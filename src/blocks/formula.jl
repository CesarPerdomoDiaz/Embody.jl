# Formulas are read, never run as Julia code: only the operations listed here exist, so
# a formula in a model file cannot do anything but arithmetic.

truth(v) = v ? 1.0 : 0.0
power(a, b) = a < 0 && !isinteger(b) ? NaN : float(a)^b
both(a, b) = truth(!iszero(a) && !iszero(b))
either(a, b) = truth(!iszero(a) || !iszero(b))
choose(condition, a, b) = iszero(condition) ? b : a

const FORMULA_TESTS = Dict{Symbol, Any}(
    :(==) => (a, b) -> truth(a == b), :(!=) => (a, b) -> truth(a != b),
    :< => (a, b) -> truth(a < b), :<= => (a, b) -> truth(a <= b),
    :> => (a, b) -> truth(a > b), :>= => (a, b) -> truth(a >= b))

const FORMULA_FUNCTIONS = merge(FORMULA_TESTS,
    Dict{Symbol, Any}(Symbol(k) => f
    for (k, f) in [collect(TRIGONOMETRY); collect(MATH_FUNCTIONS)]),
    Dict{Symbol, Any}(
        :+ => +, :- => -, :* => *, :/ => /, :^ => power, :! => a -> truth(iszero(a)),
        :abs => abs, :sqrt => safe_sqrt, :min => min, :max => max, :hypot => hypot,
        :clamp => clamp, :mod => mod, :rem => rem, :ifelse => choose))

const FORMULA_CONSTANTS = Dict{Symbol, Float64}(:pi => pi, :π => pi, :Inf => Inf)

struct NumberNode
    value::Float64
end
struct InputNode{I} end                 # a scalar input
struct ElementNode{I}                   # one element of a vector or matrix input
    k::Int
end
struct TimeNode end
struct CallNode{F, A <: Tuple}
    f::F
    arguments::A
end

evaluate(n::NumberNode, u, t) = n.value
evaluate(::InputNode{I}, u, t) where {I} = u[I][]
evaluate(n::ElementNode{I}, u, t) where {I} = u[I][n.k]
evaluate(::TimeNode, u, t) = t
evaluate(n::CallNode, u, t) = n.f(evaluate_all(n.arguments, u, t)...)
evaluate_all(::Tuple{}, u, t) = ()
function evaluate_all(nodes::Tuple, u, t)
    (evaluate(first(nodes), u, t), evaluate_all(Base.tail(nodes), u, t)...)
end

# Turn parsed text into nodes. Comparisons are also collected in `tests`, since the
# result may jump when one changes.
function formula_node(e, signals, tests)
    node(x) = formula_node(x, signals, tests)
    fail(message) = throw(ArgumentError("formula: $message"))
    e isa Real && !(e isa Bool) && return NumberNode(e)
    if e isa Symbol
        k = findfirst(==(e) ∘ first, signals)
        if k !== nothing
            isempty(last(signals[k])) ||
                fail("`$e` is not a scalar; use one element, such as `$e[1]`")
            return InputNode{k}()
        end
        e === :t && return TimeNode()
        haskey(FORMULA_CONSTANTS, e) && return NumberNode(FORMULA_CONSTANTS[e])
        fail("unknown name `$e`; the inputs are $(quoted_list(first.(signals)))")
    end
    e isa Expr || fail("cannot use `$e` here")
    if e.head === :ref
        name, indices = e.args[1], e.args[2:end]
        k = findfirst(==(name) ∘ first, signals)
        k === nothing && fail("there is no input `$name`")
        size = last(signals[k])
        length(indices) == length(size) && all(i -> i isa Int, indices) &&
        checkbounds(Bool, CartesianIndices(size), indices...) ||
            fail("`$e` is not an element of `$name`, which is a $(describe_size(size))")
        return ElementNode{k}(LinearIndices(size)[indices...])
    elseif e.head === :call && e.args[1] isa Symbol
        name = e.args[1]
        haskey(FORMULA_FUNCTIONS, name) || fail("unknown function `$name`; available are " *
             quoted_list(
            sort!([string(k) for k in keys(FORMULA_FUNCTIONS) if Base.isidentifier(k)]);
            limit = 50))
        call = CallNode(FORMULA_FUNCTIONS[name], Tuple(map(node, e.args[2:end])))
        (haskey(FORMULA_TESTS, name) || name in (:floor, :ceil, :round)) &&
            push!(tests, call)
        name === :sign &&
            push!(tests, CallNode(FORMULA_TESTS[:>], (call.arguments..., NumberNode(0))))
        return call
    elseif e.head === :comparison       # a < b < c
        parts = [node(Expr(:call, e.args[i], e.args[i - 1], e.args[i + 1]))
                 for i in 2:2:length(e.args)]
        return foldl((a, b) -> CallNode(both, (a, b)), parts)
    elseif e.head in (:&&, :||)
        return CallNode(e.head === :&& ? both : either, Tuple(map(node, e.args)))
    elseif e.head === :if && length(e.args) == 3
        return CallNode(choose, Tuple(map(node, e.args)))
    elseif e.head === :block && count(x -> !(x isa LineNumberNode), e.args) == 1
        return node(only(filter(x -> !(x isa LineNumberNode), e.args)))
    end
    fail("cannot use `$e`; only arithmetic, comparisons and functions are allowed")
end

"""
    Formula(expression; inputs = "u")

Computes a formula of its inputs: `Formula("0.5 * rho * V^2 * S"; inputs = "rho, V, S")`.

`inputs` lists the names used, with sizes for vectors and matrices, whose elements are
written `w[2]`: `Formula("w[1]^2 + w[2]^2"; inputs = "w[2]")`. Several formulas
separated by `;` give a vector.

You can use `t` for time, `pi`, numbers, `+ - * / ^`, comparisons, `&&`, `||`, `!`,
`condition ? a : b`, and the functions `sin cos tan asin acos atan atan2 sinh cosh tanh
exp log log10 sqrt square reciprocal abs sign floor ceil round min max hypot clamp mod
rem ifelse`. For anything more, use [`JuliaFunction`](@ref).

Ports: one input for each name, and output `out`.
"""
struct Formula{N <: Tuple, T <: Tuple} <: AbstractBlock
    expression::String
    signals::Vector{Pair{Symbol, Dims}}
    nodes::N
    tests::T
end

function Formula(expression::AbstractString; inputs::AbstractString = "u")
    signals = parse_signals(inputs)
    parsed = try
        Meta.parse(expression)
    catch e
        e isa Meta.ParseError || rethrow()
        throw(ArgumentError("formula: cannot read $(repr(expression)); check brackets and operators"))
    end
    parsed isa Expr && parsed.head in (:incomplete, :error) &&
        throw(ArgumentError("formula: $(repr(expression)) is not complete"))
    parts = parsed isa Expr && parsed.head === :toplevel ?
            filter(x -> !(x isa LineNumberNode), parsed.args) : [parsed]
    any(isnothing, parts) && throw(ArgumentError("the formula is empty"))
    tests = CallNode[]
    nodes = Tuple(formula_node(p, signals, tests) for p in parts)
    try     # a function with the wrong number of arguments shows up when it is used
        evaluate_all(nodes, map(s -> ones(last(s)), Tuple(signals)), 0.0)
    catch e
        e isa MethodError || rethrow()
        throw(ArgumentError("formula: a function has the wrong number of arguments"))
    end
    return Formula(String(expression), signals, nodes, Tuple(tests))
end

inports(b::Formula) = signal_ports(b.signals)
outports(b::Formula) = (Port(:out; size = port_size(length(b.nodes))),)
function outputs!(y, b::Formula, x, z, u, t)
    (store_values!(y[1], evaluate_all(b.nodes, u, t)); nothing)
end
function store_values!(y, values)
    for k in eachindex(values)
        y[k] = values[k]
    end
end

condition_count(b::Formula) = length(b.tests)
function conditions!(on, b::Formula, x, z, u, t)
    values = evaluate_all(b.tests, u, t)
    for k in eachindex(values)
        on[k] = isodd(isfinite(values[k]) ? trunc(values[k]) : 0.0)
    end
    return nothing
end

"""
    JuliaFunction(f; inputs = "u", outputs = "y")

Calls your own Julia function, like the MATLAB Function block. `inputs` and `outputs`
list names, with sizes for vectors and matrices:

```julia
function lift(V, alpha, wind)          # scalars are numbers, vectors are arrays
    q = 0.5 * 1.225 * (V - wind[1])^2
    return q * 16 * 5.7 * alpha, q     # several outputs are returned as a tuple
end
JuliaFunction(lift; inputs = "V, alpha, wind[3]", outputs = "L, q")
```

The function must depend only on its inputs, because the solver may call it many times
for each step and go back. Its inputs must not be changed. For time, connect a
[`Clock`](@ref); for memory, use an [`Integrator`](@ref) or [`UnitDelay`](@ref).

A model file stores only the function's name. Define the function at the Julia prompt,
or `include` it, before loading the model, so that opening a model never runs code
that came with it.

Ports: one input and one output for each name.
"""
struct JuliaFunction{F} <: AbstractBlock
    f::F
    inputs::Vector{Pair{Symbol, Dims}}
    outputs::Vector{Pair{Symbol, Dims}}
end
function JuliaFunction(f; inputs::AbstractString = "u", outputs::AbstractString = "y")
    JuliaFunction(f, parse_signals(inputs), parse_signals(outputs))
end

inports(b::JuliaFunction) = signal_ports(b.inputs)
outports(b::JuliaFunction) = signal_ports(b.outputs)

argument(v::AbstractArray{<:Any, 0}) = v[]
argument(v) = v

function outputs!(y, b::JuliaFunction, x, z, u, t)
    result = b.f(map(argument, u)...)
    if length(y) == 1
        store_result!(y[1], result, b, 1)
    else
        result isa Tuple && length(result) == length(y) || throw(ArgumentError(
            "function `$(b.f)` must return $(length(y)) values, one for each output, as a tuple"))
        foreach((k, part, value) -> store_result!(part, value, b, k), ntuple(identity, length(y)), y, result)
    end
    return nothing
end

function store_result!(y, value, b, k)
    value isa Union{Real, AbstractArray{<:Real}} && size(value) == size(y) ||
        throw(ArgumentError(
            "function `$(b.f)` returned $(value isa Union{Real,AbstractArray} ? "a $(describe_size(size(value)))" : "a $(typeof(value))") " *
            "for output `$(first(b.outputs[k]))`, which should be a $(describe_size(size(y)))"))
    y .= value
    return nothing
end
