# Design note 001: the simulation engine

**Status:** approved for Phase 1.

This note covers the three things every block depends on: the block interface,
signals and timing. They are expensive to change later.

## Goals

- Work the way control engineers expect: wire blocks together, press run.
- Support continuous dynamics and sampled controllers at several rates.
- Carry vectors and matrices, because flight dynamics needs them.
- Let users write their own blocks in a few lines of plain Julia.
- Allow linearisation later (Phase 4) without redesigning blocks.

**Not in Phase 1:** solving algebraic loops, variable-size signals, blocks that
run only when triggered, physical (acausal) components, C code generation.

## 1. Block interface

Each block is an immutable Julia struct holding its parameters. Its behaviour is
given by functions, and a block defines only the ones it needs.

| Function | Purpose | Default |
|---|---|---|
| `inports(b)` | Input ports | none |
| `outports(b)` | Output ports | none |
| `feedthrough(b)` | For each input, does an output depend on it immediately? | `true` for all |
| `sample_time(b)` | `Continuous()` or `Periodic(period)` | `Continuous()` |
| `initial_continuous(b)` | Starting continuous state `x` | empty |
| `initial_discrete(b)` | Starting discrete state `z` | empty |
| `switch_times(b)` | Known times at which outputs jump | none |
| `outputs!(y, b, x, z, u, t)` | Compute outputs | does nothing |
| `derivatives!(dx, b, x, z, u, t)` | Compute the rate of change of `x` | does nothing |
| `update!(znext, b, x, z, u, t)` | Compute the next discrete state | keeps `z` |
| `condition_count(b)` | How many conditions the solver must watch | 0 |
| `conditions!(on, b, x, z, u, t)` | Say which conditions hold | does nothing |
| `event!(x, b, k, on, z, u, t)` | Change `x` when condition `k` has changed | does nothing |
| `start!(x, z, b, u, t)` | Set states from the first inputs | does nothing |
| `accept!(z, b, x, u, t)` | Remember a completed step (continuous blocks) | does nothing |
| `largest_step(b)` | The longest step allowed | no limit |

`u` and `y` are indexed by port: `u[1]` is the first input.

Example, a scalar integrator:

```julia
struct Integrator <: AbstractBlock
    x0::Float64
end

inports(::Integrator)  = (Port(:in),)
outports(::Integrator) = (Port(:out),)
feedthrough(::Integrator) = (false,)
initial_continuous(b::Integrator) = [b.x0]

outputs!(y, ::Integrator, x, z, u, t)      = (y[1][] = x[1]; nothing)
derivatives!(dx, ::Integrator, x, z, u, t) = (dx[1] = u[1][]; nothing)
```

Rules for block authors:

1. These functions have no side effects. The solver may call them many times per
   step, and may go back and retry a step. Memory belongs in `x` or `z`.
2. `outputs!` must not read an input declared as non-feedthrough, because that
   value may not be computed yet. A test helper will check this.
3. Do not force values to `Float64` inside these functions. Linearisation will
   pass special number types through them to obtain exact derivatives.
4. A periodic block cannot have continuous states.

`feedthrough` defaults to `true` because that is the safe mistake: a wrong `true`
reports a loop that is not there, but a wrong `false` gives wrong results silently.

## 2. Signals and ports

- A signal is a real scalar, vector or matrix with a size fixed before the run.
- A port has a name, a size and optional metadata:

```julia
Port(:omega; size = (3,), unit = "rad/s", frame = "body")
```

- Connected ports must have equal sizes. Nothing is silently expanded or reshaped.
- If both ends declare a unit and they differ, that is an error. The same applies
  to frames. An undeclared unit or frame matches anything. Units are compared as
  text and never converted; angles are in radians by convention.
- One output can feed many inputs. Every input has exactly one source.
- A bus is a vector whose port also declares the names inside it. Two ports that both
  declare names must agree. An ordinary block treats a bus as a vector.

**Storage:** all signals live in one flat array, and blocks receive views into it.
This aims for no memory allocation per step, which the Task 16 benchmark will check.

## 3. From model to simulation

A model is built by naming blocks and connecting `"block.port"` pairs:

```julia
m = Model("example")
add!(m, "source", Constant(3))
add!(m, "speed", Integrator())
connect!(m, "source.out" => "speed.in")
```

`connect!` rejects a bad connection immediately. `check_model` finds what can only
be judged once the model is finished: unconnected inputs and algebraic loops.

`compile(model)` runs once before a simulation:

1. Flatten subsystems, giving blocks path names such as `autopilot/pitch/pid`.
2. Check connections, sizes, units and frames. Report all problems together.
3. Sort blocks so each runs after the blocks its feedthrough inputs depend on.
   Ties follow the order blocks were added, so results are repeatable.
4. If sorting fails, report an algebraic loop and name the blocks in it.
5. Assign storage for signals and states.

To evaluate the model at a time `t`, the engine calls `outputs!` on each block in
sorted order, then `derivatives!` on each block with continuous states.

## 4. Timing

**Exact sample times.** Periods are stored as fractions of a second (`1//100`, not
`0.01`). The engine finds the largest base period that divides them all and counts
whole-number ticks from it, so clocks at different rates never drift apart.
A decimal such as `0.01` is accepted and converted to a fraction.

Every sampled block runs at the start of the run, and then at multiples of its period
after the start. The solver stops only at ticks where some block is due.

**At each tick:**

1. Compute outputs in sorted order. Sampled blocks that are due compute new
   outputs; those that are not due keep their previous values.
2. Record the signals. The values just before the tick are recorded too.
3. Call `update!` on all due blocks, using the signals from step 1. All new states
   take effect together, so block order cannot change the result.
4. Restart the solver from this point and integrate to the next tick.

Between ticks, the outputs of sampled blocks are held constant. A unit delay
therefore outputs the input from exactly one of its own samples earlier.

**Loops through sampled blocks.** A loop must contain a non-feedthrough input to be
accepted, even if its blocks run at different rates. This rejects some models that
could run, but keeps the rule simple. Adding a unit delay resolves it.

**Events.** Steps have known switching times (`switch_times`), so the solver stops
exactly there. Until it does, blocks are only shown times before the switch, so no
value from after a jump leaks into the step leading up to it. Both sides of the
jump are recorded.

Other switches depend on the signals, so blocks declare *conditions*. If one changes
during a step, that step mixed values from before and after. The engine finds the time
of the change, repeats the step to end there, records both sides, lets blocks react
through `event!`, and restarts. An event can cause another, so this repeats until
nothing changes.

- A condition that changes and changes back within a single step is missed. Use a
  smaller `maxstep` if a signal has pulses shorter than a step.
- Some systems switch back and forth without end, such as `x' = -sign(x)` at zero.
  After 20 events very close together, the engine takes steps of `maxstep / 20` and
  accepts their error, until the switching stops.

**Memory of the past.** A time delay or rate limiter needs earlier signals. `accept!`
is called only for steps that are kept, so a step that is repeated leaves no trace.

**Solvers.** DifferentialEquations.jl's component packages do the integration.
Variable-step is the default, with steps no longer than 1/50 of the run unless
`maxstep` says otherwise. Fixed-step, for repeatable runs, is still to come; the step
must divide the base period exactly.

**Recording.** Every signal is recorded at every solver step. This is simple and
good for debugging, but memory grows with model size and run length. For large models,
`save` in `simulate` names the signals to keep.

## 5. Model files

Models are saved as TOML with a `format_version`, by `save_model` and the editor.

- **Loading a model never runs code from the file.** Block types are looked up in a
  list of registered blocks, and unknown names are errors.
- A parameter can refer to a value supplied at run time: `kp = { param = "Kp" }`.
  It is looked for in the call, then the file, then the Julia workspace.
  This is a name lookup, not an expression.
- `[[blocks]]` is a list rather than a table of names, because the order of blocks
  is part of the model.
- A `JuliaFunction` block stores the name of a function, which must already exist in the
  workspace. Julia's own functions are refused, so that a file cannot name `exit` or `rm`.
- A `Formula` is read into a small tree of allowed operations. It is never evaluated as
  Julia code.
- The blocks, connections and layout of a subsystem are stored inside its own entry, as
  `[[blocks.blocks]]` and so on.
- Block positions go in an optional `[layout]` section that the engine ignores.
- Comments in a file are lost when the editor saves it.

## 6. Decisions

| # | Decision | Choice | Trade-off |
|---|---|---|---|
| 1 | Signal sizes | Stated on each block, scalar by default | Simple with clear errors, but more typing than working sizes out automatically |
| 2 | Algebraic loops | Report an error | Some valid models need a delay or rearranging |
| 3 | Unit mismatches | Error, with no conversion | Safer, but `deg` to `rad` needs an explicit block |
| 4 | Model evaluation | One rate-aware engine using DifferentialEquations.jl solvers | Less automatic simplification than ModelingToolkit |
| 5 | Oldest Julia version | 1.10 | Cannot use features from newer versions |

## 7. How we will know it works

- Step into an integrator gives a ramp.
- First and second order step responses match their exact solutions.
- Two sampled blocks at different rates stay aligned over a long run.
- A sampled PI controller on a motor matches an exact, independent calculation
  (`test/test_motor_demo.jl`). The same is to be done for the PID block.
- Reordering the blocks in a model does not change its results beyond rounding.
