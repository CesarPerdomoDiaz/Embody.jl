"""
    JuliaLink

Block-diagram modelling and simulation of dynamic systems.

Models can be built in code or in the graphical editor (`open_editor()`), then simulated.
See `docs/design/001-engine.md` for the design.
"""
module JuliaLink

using LinearAlgebra: mul!
import HTTP, JSON, Random, TOML
using OrdinaryDiffEqTsit5: Tsit5
using SciMLBase: ODEProblem, ReturnCode, add_tstop!, change_t_via_interpolation!, check_error,
    derivative_discontinuity!, init, step!

export AbstractBlock, Port, Continuous, Periodic, check_block
export Model, add!, connect!, check_model, execution_order
export simulate, SimulationResult, save_csv
export open_editor, load_model, save_model, register_block!, Setting
export Constant, Step, Sine, Clock
export Gain, Sum, Product, Abs, Sqrt, Trigonometry, MathFunction, MinMax, DotProduct, CrossProduct, Formula, JuliaFunction
export Integrator, Derivative, TransferFunction, StateSpace, LowPassFilter, TimeDelay
export ZeroOrderHold, UnitDelay, DiscreteIntegrator, DiscreteTransferFunction, DiscreteStateSpace
export Saturation, RateLimiter, DeadZone, Switch, Compare, Logic, Lookup1D, Lookup2D
export Mux, Demux, Selector, BusCreator, BusSelector, Subsystem, Inport, Outport, Scope, ToWorkspace

include("interface.jl")
include("check.jl")
include("blocks/basic.jl")
include("blocks/math.jl")
include("blocks/routing.jl")
include("blocks/linear.jl")
include("blocks/sampled.jl")
include("blocks/functions.jl")
include("blocks/logic.jl")
include("blocks/tables.jl")
include("blocks/history.jl")
include("blocks/buses.jl")
include("blocks/formula.jl")
include("blocks/subsystem.jl")
include("model.jl")
include("flatten.jl")
include("order.jl")
include("sampling.jl")
include("compile.jl")
include("simulate.jl")
include("library.jl")
include("workspace.jl")
include("modelfile.jl")
include("editor.jl")
include("precompile.jl")

end
