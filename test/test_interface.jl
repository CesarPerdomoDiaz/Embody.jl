module InterfaceTests

using SimulationLink, Test
import InteractiveUtils
using SimulationLink: inports, outports, feedthrough, sample_time,
                      initial_continuous, initial_discrete, outputs!, derivatives!, update!

struct Empty <: AbstractBlock end

# The Julia prompt loads InteractiveUtils. A name exported by both works in neither.
@testset "exported names are free at the Julia prompt" begin
    @test isempty(intersect(names(SimulationLink), names(InteractiveUtils)))
    @test isempty(intersect(names(SimulationLink), names(Base)))
end

# One output, one input; reads the input whatever `ft` claims.
struct Reader <: AbstractBlock
    ft::Tuple
end
SimulationLink.inports(::Reader) = (Port(:in),)
SimulationLink.outports(::Reader) = (Port(:out),)
SimulationLink.feedthrough(block::Reader) = block.ft
SimulationLink.outputs!(y, ::Reader, x, z, u, t) = (y[1][] = u[1][]; nothing)

struct PeriodicWithState <: AbstractBlock end
SimulationLink.sample_time(::PeriodicWithState) = Periodic(0.1)
SimulationLink.initial_continuous(::PeriodicWithState) = [0.0]

struct DuplicatePorts <: AbstractBlock end
SimulationLink.inports(::DuplicatePorts) = (Port(:in), Port(:in))

# A user-defined sampled block: output is the previous input.
struct Delay <: AbstractBlock end
SimulationLink.inports(::Delay) = (Port(:in),)
SimulationLink.outports(::Delay) = (Port(:out),)
SimulationLink.feedthrough(::Delay) = (false,)
SimulationLink.sample_time(::Delay) = Periodic(0.1)
SimulationLink.initial_discrete(::Delay) = [0.0]
SimulationLink.outputs!(y, ::Delay, x, z, u, t) = (y[1][] = z[1]; nothing)
SimulationLink.update!(znext, ::Delay, x, z, u, t) = (znext[1] = u[1][]; nothing)

@testset "Port" begin
    port = Port(:omega; size = (3,), unit = "rad/s", frame = "body")
    @test (port.name, port.size, port.unit, port.frame) == (:omega, (3,), "rad/s", "body")
    @test Port(:a).size == ()
    @test_throws ArgumentError Port(:a; size = (0,))
    @test_throws ArgumentError Port(:a; size = (2, 2, 2))
end

@testset "Periodic" begin
    @test Periodic(0.01).period === 1 // 100
    @test Periodic(1 // 3).period === 1 // 3
    @test Periodic(2).period === 2 // 1
    for bad in (0, -0.1, Inf, NaN)
        @test_throws ArgumentError Periodic(bad)
    end
end

@testset "defaults" begin
    block = Empty()
    @test inports(block) == outports(block) == feedthrough(block) == ()
    @test sample_time(block) === Continuous()
    @test isempty(initial_continuous(block)) && isempty(initial_discrete(block))
    znext = [0.0]
    update!(znext, block, Float64[], [5.0], (), 0.0)
    @test znext == [5.0]
end

@testset "check_block" begin
    @test check_block(Empty())
    @test check_block(Delay())
    @test check_block(Reader((true,)))
    @test_throws "reads input `in`" check_block(Reader((false,)))
    @test_throws "one Bool per input" check_block(Reader(()))
    @test_throws "continuous states" check_block(PeriodicWithState())
    @test_throws "unique" check_block(DuplicatePorts())
end

end
