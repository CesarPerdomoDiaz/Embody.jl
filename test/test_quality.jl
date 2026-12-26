module QualityTests

# What a good Julia package should have, apart from working.
using SimulationLink, Test
import Aqua

# Unused or unlimited dependencies, ambiguous methods, methods added to types of others, and so on.
Aqua.test_all(SimulationLink)

@testset "every public name has a help text" begin
    # `linearize` is another name for `linearise`, so look up what a name stands for.
    function has_help(name)
        binding = Base.Docs.aliasof(Base.Docs.Binding(SimulationLink, name))
        return haskey(Base.Docs.meta(SimulationLink), binding)
    end
    @test filter(!has_help, names(SimulationLink)) == []
end

end
