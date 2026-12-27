"""
    Inport(; size = ())

An input of a [`Subsystem`](@ref). Its name in the inner model is the name of the port.

In the top diagram it is an input of the whole model. It is 0 in a run, unless
[`trim`](@ref) has given it a value, and [`linearise`](@ref) uses it as an input.

Ports: output `out`, of the given `size`.
"""
struct Inport{N} <: AbstractBlock
    size::Dims{N}
    Inport(; size::Dims{N} = ()) where {N} = new{N}(size)
end

"""
    Outport(; size = ())

An output of a [`Subsystem`](@ref). Its name in the inner model is the name of the port.

In the top diagram it is an output of the whole model, which [`linearise`](@ref) uses.

Ports: input `in`, of the given `size`.
"""
struct Outport{N} <: AbstractBlock
    size::Dims{N}
    Outport(; size::Dims{N} = ()) where {N} = new{N}(size)
end

outports(block::Inport) = (Port(:out; size = block.size),)
inports(block::Outport) = (Port(:in; size = block.size),)
outputs!(y, ::Inport, x, z, u, t) = (fill!(y[1], 0); nothing)     # only in the top diagram

"""
    Subsystem(model; runs = "always", states = "held", outputs = "held")

A model used as one block, to keep large diagrams readable. Its ports are the
[`Inport`](@ref) and [`Outport`](@ref) blocks of `model`, in the order they were added.
`add!` accepts a model directly:

```julia
inner = Model("controller")
add!(inner, "error", Inport())
add!(inner, "gain", Gain(5))
add!(inner, "command", Outport())
connect!(inner, "error.out" => "gain.in")
connect!(inner, "gain.out" => "command.in")

add!(model, "controller", inner)           # with ports controller.error and controller.command
```

The model is copied, so later changes to it have no effect. To use a model in several
places and change it in one, see [`ModelReference`](@ref). Signals inside have names such as
`result["controller/gain.out"]`.

By default a subsystem changes only how a diagram looks, never its results. `runs` can make it
run only some of the time:

- `"enabled"`: while the signal at an extra input, `enable`, is above 0. The rest of the time
  its states stay as they are, and so do its outputs, or with `outputs = "reset"` they are 0.
  When enabled again it continues, or with `states = "reset"` starts afresh.
- `"rising"`, `"falling"` or `"either"`: once each time the signal at an extra input, `trigger`,
  goes from 0 or less to above 0, or back, or both. In between, its outputs are held. Only blocks
  that do not depend on time can be inside. For memory, use a [`UnitDelay`](@ref) with a period of 0.

Until a subsystem first runs, its outputs are 0.

```julia
add!(model, "hold", inner; runs = "enabled", states = "reset")
connect!(model, "engaged.out" => "hold.enable")
```
"""
struct Subsystem{M} <: AbstractBlock      # M is always Model, which is defined later
    model::M
    runs::String
    states::String
    outputs::String
    file::String                          # that the model comes from, or ""
    variables::Dict{String, Any}           # given to that file

    function Subsystem(model; runs = "always", states = "held", outputs = "held",
            file = "", variables = Dict{String, Any}())
        for (what, value, options) in (("runs", runs, RUNS), ("states", states, HELD), (
            "outputs", outputs, HELD))
            string(value) in options ||
                throw(ArgumentError("`$what` must be one of $(quoted_list(options)); got `$value`"))
        end
        block = new{typeof(model)}(
            model, string(runs), string(states), string(outputs), file, variables)
        port = control_port(block)
        isempty(port) ||
            !any(i -> model.names[i] == string(only(port).name), inner_ports(block, Inport)) ||
            throw(ArgumentError(
                "the subsystem has an Inport named `$(only(port).name)`, which is the name of the port that makes it run; rename the Inport"))
        return block
    end
end

const RUNS = ["always", "enabled", "rising", "falling", "either"]
const HELD = ["held", "reset"]

function control_port(block::Subsystem)
    block.runs == "always" ? () : (Port(block.runs == "enabled" ? :enable : :trigger),)
end
function inner_ports(block::Subsystem, kind)
    [i for (i, inner) in enumerate(block.model.blocks) if inner isa kind]
end
function inports(block::Subsystem)
    (
        Tuple(Port(Symbol(block.model.names[i]); size = block.model.blocks[i].size)
        for i in inner_ports(block, Inport))...,
        control_port(block)...)
end
function outports(block::Subsystem)
    Tuple(Port(Symbol(block.model.names[i]); size = block.model.blocks[i].size)
    for i in inner_ports(block, Outport))
end
