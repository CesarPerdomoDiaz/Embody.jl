# Steps of a fixed length, as in a real-time program.

const FIXED_METHODS = ["euler", "heun", "rk4"]

function run_fixed_steps!(simulation::Simulation, x, step, method)
    (; compiled, jumps) = simulation
    times = step_times(step, compiled.base_s, compiled.multiples,
        simulation.origin, simulation.stop, simulation.start)
    compiled.largestStep_s >= Float64(Periodic(step).period) || throw(ArgumentError(
        "the step must not exceed $(compiled.largestStep_s) s, because of a time delay or a fast wave in the model"))
    advance! = fixed_step(method, length(compiled.x))
    for (t, next) in zip(times, times[2:end])
        # Until the step ends, blocks see only times before anything switches.
        k = searchsortedfirst(jumps, nextfloat(t))
        jumping = k <= length(jumps) && jumps[k] <= next
        limit_s = max(t, prevfloat(jumping ? jumps[k] : next))
        advance!(
            (dx, x, t) -> evaluate_derivatives!(
                dx, compiled, x, min(t, limit_s); trying = true),
            x, t, next - t)
        all(isfinite, x) ||
            error("simulation failed at t = $next s. A signal may be growing " *
                  "without limit, or the step may be too long; try a shorter one")
        if !isempty(compiled.controls) && conditions_changed!(compiled, x, limit_s)
            # A subsystem that was switched off during the step holds what it had at the start of it.
            settle!(compiled, x, limit_s)
            record!(simulation, x, next, limit_s)
            finish_moment!(compiled)
            jumping && record_jump!(simulation, x, next)
        elseif jumping || conditions_changed!(compiled, x, next)
            record!(simulation, x, next, limit_s)
            record_jump!(simulation, x, next)
        else
            record!(simulation, x, next)
        end
        carry_on(simulation, next) || return finish_run(simulation, x, next)
    end
    return finish_run(simulation, x, simulation.stop)
end

# A function that moves `x` from time t to t + h in one step.
function fixed_step(method, stateCount)
    method in FIXED_METHODS ||
        throw(ArgumentError("unknown method `$method`; with a `step`, use one of $(quoted_list(FIXED_METHODS))"))
    k1, k2, k3, k4, trial = ntuple(_ -> zeros(stateCount), 5)
    return function (rate!, x, t, stepLength_s)
        rate!(k1, x, t)
        if method == "euler"
            x .+= stepLength_s .* k1
        elseif method == "heun"
            rate!(k2, trial .= x .+ stepLength_s .* k1, t + stepLength_s)
            x .+= stepLength_s / 2 .* (k1 .+ k2)
        else
            rate!(k2, trial .= x .+ stepLength_s / 2 .* k1, t + stepLength_s / 2)
            rate!(k3, trial .= x .+ stepLength_s / 2 .* k2, t + stepLength_s / 2)
            rate!(k4, trial .= x .+ stepLength_s .* k3, t + stepLength_s)
            x .+= stepLength_s / 6 .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
        end
        return nothing
    end
end
