# JuliaLink

An open source block-diagram modelling and simulation tool in Julia, aimed at
aerospace control systems and flight dynamics.

**Status:** early development. Small continuous models can be built in the
graphical editor or in Julia code, and simulated. Sampled controllers, subsystems
and flight dynamics do not exist yet, and the interface may change.

## The editor

```
julia --project=. -i -e "using JuliaLink; open_editor()"
```

This opens the editor in its own window, using Edge or Chrome if installed and
your default browser otherwise. Pick **Examples → motor speed** and press **Run**.
Use `open_editor("motor.toml")` to work on a particular file.

The editor and the Julia prompt share one workspace, like Simulink and MATLAB:

```julia
Kp = 3                  # type Kp in a block to use it; run again after changing it
out.time                # after a run, `out` holds the results
out["speed.in"]         # the signal shown by the scope named "speed"
```

A variable stored in the model wins over one of the same name in the workspace. Store
the values a model needs in the model if others should be able to run it.

Everything stays on your computer. Models are saved as readable TOML files, which
also work from Julia: `simulate(load_model("motor.toml"); stop = 5)`.

The first start on a new computer takes a few minutes, while Julia downloads and
compiles packages.

## Example in code

A step that switches on at 1 second, fed into an integrator, gives a ramp:

```julia
using JuliaLink

m = Model("ramp")
add!(m, "step", Step(time = 1))
add!(m, "x", Integrator())
add!(m, "scope", Scope())
connect!(m, "step.out" => "x.in")
connect!(m, "x.out" => "scope.in")

result = simulate(m; stop = 5)
result.time          # times in seconds
result["scope.in"]   # the ramp, ending at 4.0
```

Blocks so far: `Constant`, `Step`, `Sine`, `Gain`, `Sum`, `Product`, `Saturation`,
`Integrator`, `TransferFunction`, `Mux`, `Demux` and `Scope`. Type `?Gain` in Julia for help on one.

## Roadmap

1. **Engine:** blocks, vector signals, continuous and sampled systems
2. **Flight dynamics:** 6-DOF motion, reference frames, atmosphere, gravity
3. **Aircraft model:** aerodynamics, propulsion, actuators, sensors, wind
4. **Control design:** trim, linearisation, autopilots, Monte Carlo
5. **Graphical editor:** first version done; subsystems and live plots to come

Design notes: [the engine](docs/design/001-engine.md) and [the editor](docs/design/002-editor.md).

## Development

Requires Julia 1.10 or later. From the repository root, run the tests with:

```
julia --project=. -e "using Pkg; Pkg.test()"
```

The editor's page is plain JavaScript in `editor/`, with nothing to build: change a
file and reload the window.

## Safety

JuliaLink is intended for research, education and early design. It is not
certified or qualified for producing flight software.

## Licence

MIT. See [LICENSE](LICENSE).
