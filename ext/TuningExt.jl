# What `tune` needs from other packages: two searches, and the disk margin of a loop.
module TuningExt

using SimulationLink: SimulationLink, LinearModel
using BlackBoxOptim: bboptimize, best_candidate
using Optim: Optim, NelderMead, optimize
using RobustAndOptimalControl: diskmargin, ss

# The loop of a "looptransfer" point includes the minus sign of negative feedback, and
# `diskmargin` expects it without.
function SimulationLink.disk_margin(loop::LinearModel)
    (; A, B, C, D, period) = loop
    return Float64(diskmargin(-(period == 0 ? ss(A, B, C, D) : ss(A, B, C, D, period))).margin)
end

# Look over the whole cube from 0 to 1, then improve the best place found.
function SimulationLink.search_cube(score, dimensions::Integer, trials::Integer)
    wideTrials = max(1, 3 * trials ÷ 4)
    wide = bboptimize(score; SearchRange = (0.0, 1.0), NumDimensions = dimensions,
        PopulationSize = clamp(10 * dimensions, 20, 50), MaxFuncEvals = wideTrials,
        TraceMode = :silent)
    # Outside the cube, the nearest place in it counts, and a little more for the distance.
    function anywhere(place)
        inside = clamp.(place, 0, 1)
        return score(inside) + sum(abs, place - inside)
    end
    optimize(anywhere, best_candidate(wide),
        NelderMead(initial_simplex = Optim.AffineSimplexer(a = 0.05, b = 0.0)),
        Optim.Options(f_calls_limit = trials - wideTrials, iterations = trials, g_abstol = 1e-5))
    return nothing
end

end
