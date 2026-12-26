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

outports(b::Inport) = (Port(:out; size = b.size),)
inports(b::Outport) = (Port(:in; size = b.size),)
outputs!(y, ::Inport, x, z, u, t) = (fill!(y[1], 0); nothing)     # only in the top diagram

"""
    Subsystem(model)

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

add!(m, "controller", inner)           # with ports controller.error and controller.command
```

The model is copied, so later changes to it have no effect. A subsystem changes only how
a diagram looks, never its results. Signals inside have names such as
`result["controller/gain.out"]`.
"""
struct Subsystem{M} <: AbstractBlock      # M is always Model, which is defined later
    model::M
end

inner_ports(b::Subsystem, kind) = [i for (i, inner) in enumerate(b.model.blocks) if inner isa kind]
inports(b::Subsystem) = Tuple(Port(Symbol(b.model.names[i]); size = b.model.blocks[i].size) for i in inner_ports(b, Inport))
outports(b::Subsystem) = Tuple(Port(Symbol(b.model.names[i]); size = b.model.blocks[i].size) for i in inner_ports(b, Outport))
