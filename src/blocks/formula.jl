# Formulas are read, never run as Julia code: only the operations listed here exist, so
# a formula in a model file cannot do anything but arithmetic.

truth(value) = value ? 1.0 : 0.0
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

evaluate(node::NumberNode, u, t) = node.value
evaluate(::InputNode{I}, u, t) where {I} = u[I][]
evaluate(node::ElementNode{I}, u, t) where {I} = u[I][node.k]
evaluate(::TimeNode, u, t) = t
evaluate(node::CallNode, u, t) = node.f(evaluate_all(node.arguments, u, t)...)
evaluate_all(::Tuple{}, u, t) = ()
function evaluate_all(nodes::Tuple, u, t)
    (evaluate(first(nodes), u, t), evaluate_all(Base.tail(nodes), u, t)...)
end

# Turn parsed text into nodes. Comparisons are also collected in `tests`, since the
# result may jump when one changes. Variables become numbers.
function formula_node(expression, signals, variables, tests)
    node(x) = formula_node(x, signals, variables, tests)
    fail(message) = throw(ArgumentError("formula: $message"))
    expression isa Real && !(expression isa Bool) && return NumberNode(expression)
    if expression isa Symbol
        k = findfirst(==(expression) ∘ first, signals)
        if k !== nothing
            isempty(last(signals[k])) ||
                fail("`$expression` is not a scalar; use one element, such as `$expression[1]`")
            return InputNode{k}()
        end
        if haskey(variables, expression)
            value = variables[expression]
            value isa Real || fail("the variable `$expression` is a $(describe_size(Base.size(value))); " *
                 "use one element, such as `$expression[1]`")
            return NumberNode(value)
        end
        expression === :t && return TimeNode()
        haskey(FORMULA_CONSTANTS, expression) &&
            return NumberNode(FORMULA_CONSTANTS[expression])
        fail("unknown name `$expression`; it is neither a variable nor an input, which are $(quoted_list(first.(signals)))")
    end
    expression isa Expr || fail("cannot use `$expression` here")
    if expression.head === :ref
        name, indices = expression.args[1], expression.args[2:end]
        k = findfirst(==(name) ∘ first, signals)
        k === nothing && !haskey(variables, name) && fail("there is no input or variable `$name`")
        size = k === nothing ? Base.size(variables[name]) : last(signals[k])
        length(indices) == length(size) && all(i -> i isa Int, indices) &&
        checkbounds(Bool, CartesianIndices(size), indices...) ||
            fail("`$expression` is not an element of `$name`, which is a $(describe_size(size))")
        k === nothing && return NumberNode(variables[name][indices...])
        return ElementNode{k}(LinearIndices(size)[indices...])
    elseif expression.head === :call && expression.args[1] isa Symbol
        name = expression.args[1]
        haskey(FORMULA_FUNCTIONS, name) || fail("unknown function `$name`; available are " *
             quoted_list(
            sort!([string(k) for k in keys(FORMULA_FUNCTIONS) if Base.isidentifier(k)]);
            limit = 50))
        call = CallNode(FORMULA_FUNCTIONS[name], Tuple(map(node, expression.args[2:end])))
        (haskey(FORMULA_TESTS, name) || name in (:floor, :ceil, :round)) &&
            push!(tests, call)
        name === :sign &&
            push!(tests, CallNode(FORMULA_TESTS[:>], (call.arguments..., NumberNode(0))))
        return call
    elseif expression.head === :comparison       # a < b < c
        parts = [node(Expr(:call, expression.args[i], expression.args[i - 1], expression.args[i + 1]))
                 for i in 2:2:length(expression.args)]
        return foldl((a, b) -> CallNode(both, (a, b)), parts)
    elseif expression.head in (:&&, :||)
        return CallNode(expression.head === :&& ? both : either, Tuple(map(node, expression.args)))
    elseif expression.head === :if && length(expression.args) == 3
        return CallNode(choose, Tuple(map(node, expression.args)))
    elseif expression.head === :block &&
           count(x -> !(x isa LineNumberNode), expression.args) == 1
        return node(only(filter(x -> !(x isa LineNumberNode), expression.args)))
    end
    fail("cannot use `$expression`; only arithmetic, comparisons and functions are allowed")
end

"""
    Formula(expression; inputs = "u", variables = (;))

Computes a formula of its inputs: `Formula("0.5 * rho * V^2 * S"; inputs = "rho, V, S")`.

`inputs` lists the names used, with sizes for vectors and matrices, whose elements are
written `w[2]`: `Formula("w[1]^2 + w[2]^2"; inputs = "w[2]")`. Several formulas
separated by `;` give a vector.

Other names are variables. In code, give their values: `Formula("K * u^2"; variables = (K = 3,))`. In the
editor and in model files, a name that is not listed there is a variable of the model or of the Julia
workspace, as in any other setting. The values are fixed during a run.

You can use `t` for time, `pi`, numbers, `+ - * / ^`, comparisons, `&&`, `||`, `!`,
`condition ? a : b`, and the functions `sin cos tan asin acos atan atan2 sinh cosh tanh
exp log log10 sqrt square reciprocal abs sign floor ceil round min max hypot clamp mod
rem ifelse`. For anything more, use [`JuliaFunction`](@ref).

Ports: one input for each name, and output `out`.
"""
struct Formula{N <: Tuple, T <: Tuple} <: AbstractBlock
    expression::String
    signals::Vector{Pair{Symbol, Dims}}
    variables::Dict{Symbol, Any}
    nodes::N
    tests::T
end

# The formulas in a text, as Julia expressions.
function parse_formula(expression)
    parsed = try
        Meta.parse(expression)
    catch err
        err isa Meta.ParseError || rethrow()
        throw(ArgumentError("formula: cannot read $(repr(expression)); check brackets and operators"))
    end
    parsed isa Expr && parsed.head in (:incomplete, :error) &&
        throw(ArgumentError("formula: $(repr(expression)) is not complete"))
    parts = parsed isa Expr && parsed.head === :toplevel ?
            filter(x -> !(x isa LineNumberNode), parsed.args) : [parsed]
    any(isnothing, parts) && throw(ArgumentError("the formula is empty"))
    return parts
end

"The names in a formula that must be variables, because they are not inputs and have no meaning of their own."
function formula_variables(expression::AbstractString, inputs::AbstractString)
    names = Set{String}()
    function visit(node)
        node isa Symbol && push!(names, string(node))
        node isa Expr || return
        foreach(visit, node.head === :call ? node.args[2:end] :
                       node.head === :comparison ? node.args[1:2:end] : node.args)
    end
    try
        foreach(visit, parse_formula(expression))
        setdiff!(names, string.(first.(parse_signals(inputs))))
    catch err         # building the block tells what is wrong
        err isa ArgumentError || rethrow()
        return Set{String}()
    end
    return setdiff!(names, ["t"; string.(keys(FORMULA_CONSTANTS))])
end

function Formula(expression::AbstractString; inputs::AbstractString = "u", variables = (;))
    signals = parse_signals(inputs)
    values = Dict{Symbol, Any}()
    for (name, value) in pairs(variables)
        Symbol(name) in first.(signals) &&
            throw(ArgumentError("formula: `$name` is an input and a variable"))
        number = as_number(value)
        number === nothing &&
            throw(ArgumentError("formula: the variable `$name` must be a number, vector or matrix"))
        values[Symbol(name)] = number
    end
    parts = parse_formula(expression)
    tests = CallNode[]
    nodes = Tuple(formula_node(part, signals, values, tests) for part in parts)
    try     # a function with the wrong number of arguments shows up when it is used
        evaluate_all(nodes, map(signal -> ones(last(signal)), Tuple(signals)), 0.0)
    catch err
        err isa MethodError || rethrow()
        throw(ArgumentError("formula: a function has the wrong number of arguments"))
    end
    return Formula(String(expression), signals, values, nodes, Tuple(tests))
end

inports(block::Formula) = signal_ports(block.signals)
outports(block::Formula) = (Port(:out; size = port_size(length(block.nodes))),)
function outputs!(y, block::Formula, x, z, u, t)
    (store_values!(y[1], evaluate_all(block.nodes, u, t)); nothing)
end
function store_values!(y, values)
    for k in eachindex(values)
        y[k] = values[k]
    end
end

condition_count(block::Formula) = length(block.tests)
function conditions!(on, block::Formula, x, z, u, t)
    values = evaluate_all(block.tests, u, t)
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

inports(block::JuliaFunction) = signal_ports(block.inputs)
outports(block::JuliaFunction) = signal_ports(block.outputs)

argument(value::AbstractArray{<:Any, 0}) = value[]
argument(value) = value

function outputs!(y, block::JuliaFunction, x, z, u, t)
    result = block.f(map(argument, u)...)
    if length(y) == 1
        store_result!(y[1], result, block, 1)
    else
        result isa Tuple && length(result) == length(y) || throw(ArgumentError(
            "function `$(block.f)` must return $(length(y)) values, one for each output, as a tuple"))
        foreach((k, part, value) -> store_result!(part, value, block, k),
            ntuple(identity, length(y)), y, result)
    end
    return nothing
end

function store_result!(y, value, block, k)
    value isa Union{Real, AbstractArray{<:Real}} && size(value) == size(y) ||
        throw(ArgumentError(
            "function `$(block.f)` returned $(value isa Union{Real,AbstractArray} ? "a $(describe_size(size(value)))" : "a $(typeof(value))") " *
            "for output `$(first(block.outputs[k]))`, which should be a $(describe_size(size(y)))"))
    y .= value
    return nothing
end
