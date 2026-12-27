"""
    Goto(tag; scope = "local", size = ())

Sends a signal, without a wire, to every [`From`](@ref) block with the same `tag`.

With `scope = "local"` they must be in the same diagram. With `"global"` they can be anywhere in the
model, inside subsystems or outside, but not in the file of a [`ModelReference`](@ref) or out of it.
A `From` takes the signal of a `Goto` in its own diagram if there is one, and else of a global one.

Tags change only how a diagram looks: the results are those of a wire. A global `Goto` in a subsystem
that runs only some of the time behaves like an [`Outport`](@ref) of it.

```julia
add!(model, "send", Goto("airspeed"))
add!(model, "receive", From("airspeed"))
connect!(model, "sensor.out" => "send.in")
connect!(model, "receive.out" => "controller.in")
```

Ports: input `in`, of the given `size`.
"""
struct Goto{N} <: AbstractBlock
    tag::String
    scope::String
    size::Dims{N}

    function Goto(tag; scope = "local", size::Dims{N} = ()) where {N}
        string(scope) in SCOPES ||
            throw(ArgumentError("`scope` must be one of $(quoted_list(SCOPES)); got `$scope`"))
        return new{N}(valid_tag(tag), string(scope), size)
    end
end

"""
    From(tag; size = ())

Receives the signal of the [`Goto`](@ref) block with the same `tag`, which must have the same `size`.

Ports: output `out`, of the given `size`.
"""
struct From{N} <: AbstractBlock
    tag::String
    size::Dims{N}
    From(tag; size::Dims{N} = ()) where {N} = new{N}(valid_tag(tag), size)
end

const SCOPES = ["local", "global"]

function valid_tag(tag)
    text = String(strip(string(tag)))
    isempty(text) && throw(ArgumentError("the tag cannot be blank"))
    any(iscntrl, text) && throw(ArgumentError("the tag must be a single line of text"))
    return text
end

inports(block::Goto) = (Port(:in; size = block.size),)
outports(block::From) = (Port(:out; size = block.size),)
outputs!(y, ::From, x, z, u, t) = (fill!(y[1], 0); nothing)      # never used in a model: `flatten` removes it
