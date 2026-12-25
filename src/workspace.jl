# Sharing variables and results with the Julia workspace: the module where people
# type at the prompt, normally `Main`. Like Simulink, a block looks for a name among
# the model's own variables first, then in the workspace. `nothing` means no workspace.
#
# Everything goes through `invokelatest`, because the editor's server started before
# the variables it reads were defined.

struct NotDefined end

global_value(workspace::Module, name::Symbol) =
    isdefined(workspace, name) ? getglobal(workspace, name) : NotDefined()

"The value of a workspace variable for use in a block, or `NotDefined()`."
workspace_value(::Nothing, name) = NotDefined()
function workspace_value(workspace::Module, name)
    value = Base.invokelatest(global_value, workspace, Symbol(name))
    value isa NotDefined && return value
    number = as_number(value)
    number === nothing && throw(ArgumentError(
        "`$name` in the Julia workspace is a $(typeof(value)); a block needs a number, vector or matrix"))
    return number
end

# Copies arrays, so that later changes in the workspace cannot alter a model.
# Returns `nothing` for anything that is not a number, vector or matrix.
as_number(v::Bool) = nothing
as_number(v::Union{Integer,AbstractFloat}) = v
as_number(v::Real) = Float64(v)     # such as pi or 1//3
as_number(v::Union{AbstractVector,AbstractMatrix}) =
    !isempty(v) && all(x -> x isa Real && !(x isa Bool), v) ? Array{Float64}(v) : nothing
as_number(v) = nothing

"Names and short descriptions of the workspace variables a block could use."
workspace_variables(::Nothing) = NamedTuple[]
workspace_variables(workspace::Module) = Base.invokelatest(list_variables, workspace)

function list_variables(workspace)
    found = NamedTuple[]
    for name in names(workspace; all = true)
        name !== :ans && Base.isidentifier(name) && isdefined(workspace, name) || continue
        value = as_number(getglobal(workspace, name))
        value === nothing || push!(found, (; name = string(name), value = short_text(value)))
    end
    return sort!(found; by = v -> v.name)
end

short_text(v::Real) = toml_value(v)
short_text(v::AbstractVector) = length(v) <= 6 ? toml_value(v) : "$(length(v))-element vector"
short_text(v::AbstractMatrix) = "$(size(v, 1))×$(size(v, 2)) matrix"

"Set the workspace variable `out`. Returns whether it worked."
set_out(::Nothing, result) = true
function set_out(workspace::Module, result)
    try
        Core.eval(workspace, Expr(:(=), :out, QuoteNode(result)))
        return true
    catch e
        e isa InterruptException && rethrow()
        return false                # such as when `out` is a constant or a function
    end
end
