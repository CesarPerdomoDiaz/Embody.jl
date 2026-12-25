# What model files and the editor know about each type of block.

"""
    Setting(name, kind, default, help; label = name)

One value a user can choose for a block. `name` is used in files and `label` in the
editor. `kind` says how the value is written:

- `:number`: a number, vector or matrix
- `:size`: the size of a signal, `[]` for a scalar or `[3]` for a 3-vector
- `:parts`: a count of scalars, or a list of sizes, for `Mux` and `Demux`
- `:text`: text

A `default` of `nothing` means the block works the value out by itself.
"""
struct Setting
    name::String
    kind::Symbol
    default::Any
    help::String
    label::String

    function Setting(name, kind, default, help; label = name)
        kind in (:number, :size, :parts, :text) || throw(ArgumentError("unknown setting kind `$kind`"))
        name in ("name", "type") && throw(ArgumentError("a setting cannot be called `$name`"))
        return new(name, kind, default, help, label)
    end
end

struct BlockType
    name::String
    type::Type
    category::String
    summary::String
    settings::Vector{Setting}
    build::Any          # setting values, in order => block
    values::Function    # block => setting values, in order
end

const LIBRARY = BlockType[]

"""
    register_block!(type; category, summary, settings, build, values)

Make a type of block available to model files and the editor.

`settings` lists its [`Setting`](@ref)s. `build` creates a block from their
values, and `values` does the reverse, returning a tuple in the same order.
A package that defines blocks should call this from its `__init__` function.

```julia
register_block!(Gain; category = "Maths", summary = "Multiplies by a constant",
    settings = [Setting("k", :number, 1.0, "Multiplier")],
    build = k -> Gain(k), values = b -> (b.k,))
```
"""
function register_block!(type::Type{<:AbstractBlock}; category, summary, settings = Setting[],
        build, values, name = string(nameof(type)))
    any(t -> t.name == name, LIBRARY) && throw(ArgumentError(
        "a block type named `$name` is already registered"))
    push!(LIBRARY, BlockType(name, type, category, summary, settings, build, values))
    return nothing
end

function find_block_type(name)
    k = findfirst(t -> t.name == name, LIBRARY)
    k === nothing && throw(ArgumentError("unknown block type `$name`"))
    return LIBRARY[k]
end

function find_block_type(b::AbstractBlock)
    k = findfirst(t -> b isa t.type, LIBRARY)
    k === nothing && throw(ArgumentError("blocks of type `$(nameof(typeof(b)))` cannot be " *
        "saved, because the type is not registered; see `register_block!`"))
    return LIBRARY[k]
end

size_setting(default = ()) = Setting("size", :size, default, "Blank for a scalar, 3 for a 3-vector, [3, 3] for a matrix"; label = "Signal size")

register_block!(Constant; category = "Sources", summary = "Outputs a fixed value",
    settings = [Setting("value", :number, 1.0, "Number, vector or matrix"; label = "Constant value")],
    build = Constant, values = b -> (b.value,))

register_block!(Step; category = "Sources", summary = "Switches from one value to another at a set time",
    settings = [Setting("time", :number, 1.0, "When it switches, in seconds"; label = "Step time"),
        Setting("before", :number, 0.0, "Value before the switch"; label = "Initial value"),
        Setting("after", :number, 1.0, "Value after the switch"; label = "Final value")],
    build = (time, before, after) -> Step(; time, before, after),
    values = b -> (b.time, b.before, b.after))

register_block!(Sine; category = "Sources", summary = "Outputs a sine wave",
    settings = [Setting("amplitude", :number, 1.0, "Height of the wave"; label = "Amplitude"),
        Setting("frequency", :number, 1.0, "In radians per second"; label = "Frequency (rad/s)"),
        Setting("phase", :number, 0.0, "In radians"; label = "Phase (rad)"),
        Setting("bias", :number, 0.0, "Added to the wave"; label = "Bias")],
    build = (amplitude, frequency, phase, bias) -> Sine(; amplitude, frequency, phase, bias),
    values = b -> (b.amplitude, b.frequency, b.phase, b.bias))

register_block!(Gain; category = "Maths", summary = "Multiplies by a constant number or matrix",
    settings = [Setting("k", :number, 1.0, "Multiplier: a number, or a matrix for a matrix product"; label = "Gain"),
        Setting("size", :size, nothing, "Blank for automatic, 3 for a 3-vector, [3, 3] for a matrix"; label = "Input size")],
    build = (k, size) -> size === nothing ? Gain(k) : Gain(k; size),
    values = b -> (b.k, b.k isa Real && b.insize == () ? nothing : b.insize))

register_block!(Sum; category = "Maths", summary = "Adds or subtracts its inputs",
    settings = [Setting("signs", :text, "++", "One + or - for each input"; label = "List of signs"), size_setting()],
    build = (signs, size) -> Sum(signs; size),
    values = b -> (join(p ? '+' : '-' for p in b.plus), b.size))

register_block!(Product; category = "Maths", summary = "Multiplies or divides its inputs, element by element",
    settings = [Setting("operations", :text, "**", "One * or / for each input"; label = "List of operations"), size_setting()],
    build = (operations, size) -> Product(operations; size),
    values = b -> (join(p ? '*' : '/' for p in b.multiply), b.size))

register_block!(Saturation; category = "Maths", summary = "Limits a signal to a range",
    settings = [Setting("lower", :number, -1.0, "Lowest output, or -inf"; label = "Lower limit"),
        Setting("upper", :number, 1.0, "Highest output, or inf"; label = "Upper limit"), size_setting()],
    build = (lower, upper, size) -> Saturation(lower, upper; size),
    values = b -> (b.lower, b.upper, b.size))

register_block!(Integrator; category = "Dynamics", summary = "Adds up its input over time",
    settings = [Setting("x0", :number, 0.0, "Starting value, which also sets the signal size"; label = "Initial condition")],
    build = Integrator, values = b -> (b.x0,))

register_block!(TransferFunction; category = "Dynamics", summary = "A linear system in powers of s",
    settings = [Setting("num", :number, [1.0], "Highest power of s first"; label = "Numerator coefficients"),
        Setting("den", :number, [1.0, 1.0], "Highest power of s first"; label = "Denominator coefficients")],
    build = TransferFunction, values = b -> (b.num, b.den))

parts_block(B, parts) = parts isa Integer ? B(parts) : B(parts...)
parts_value(sizes) = all(isempty, sizes) ? length(sizes) : sizes

register_block!(Mux; category = "Routing", summary = "Joins signals into one vector",
    settings = [Setting("inputs", :parts, 2, "Number of scalars, or a list of sizes such as [[3], []]"; label = "Number of inputs")],
    build = parts -> parts_block(Mux, parts), values = b -> (parts_value(b.sizes),))

register_block!(Demux; category = "Routing", summary = "Splits a vector into parts",
    settings = [Setting("outputs", :parts, 2, "Number of scalars, or a list of sizes such as [[3], []]"; label = "Number of outputs")],
    build = parts -> parts_block(Demux, parts), values = b -> (parts_value(b.sizes),))

register_block!(Scope; category = "Viewing", summary = "Plots a signal",
    settings = [size_setting()], build = size -> Scope(; size), values = b -> (b.size,))
