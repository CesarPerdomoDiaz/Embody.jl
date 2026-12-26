module BasicBlockTests

using SimulationLink, LinearAlgebra, Test
using SimulationLink: inports, outports, feedthrough, initial_continuous, outputs!,
                      derivatives!

# Evaluate a block with one output, for number type T.
function output(b, inputs...; x = initial_continuous(b), T = Float64)
    y = map(p -> zeros(T, p.size), outports(b))
    outputs!(y, b, x, Float64[], inputs, 0.0)
    return y[1]
end

function derivative(b, input)
    x = initial_continuous(b)
    dx = zeros(eltype(input), length(x))
    derivatives!(dx, b, x, Float64[], (input,), 0.0)
    return dx
end

const M = [1.0 2.0; 3.0 4.0]

@testset "Constant" begin
    for v in (3, [1, 2, 3], M)
        b = Constant(v)
        @test check_block(b)
        @test outports(b)[1].size == size(v)
        @test output(b) == collect(v)
    end
    v = [1.0, 2.0]
    b = Constant(v)
    v[1] = 99
    @test output(b) == [1.0, 2.0]
end

@testset "Gain" begin
    @test check_block(Gain(2))
    @test check_block(Gain(2; size = (2, 2)))
    @test feedthrough(Gain(2)) == (true,)
    @test output(Gain(2), fill(3.0))[] == 6.0
    @test output(Gain(-0.5; size = (3,)), [2.0, 4.0, 6.0]) == [-1.0, -2.0, -3.0]
    @test output(Gain(2; size = (2, 2)), M) == 2M
end

@testset "matrix Gain" begin
    K = [1 2 3; 4 5 6]
    b = Gain(K)
    @test check_block(b)
    @test (inports(b)[1].size, outports(b)[1].size) == ((3,), (2,))
    @test output(b, [1.0, 0.0, -1.0]) == [-2, -2]

    U = [1.0 2.0; 3.0 4.0; 5.0 6.0]
    b = Gain(K; size = (3, 2))
    @test check_block(b)
    @test outports(b)[1].size == (2, 2)
    @test output(b, U) == K * U

    @test output(Gain(Diagonal([1, 2, 3])), [1.0, 1.0, 1.0]) == [1, 2, 3]
    third = big(1) / 3
    @test output(Gain([1 1]), [third, third]; T = BigFloat) == [2third]

    K[1] = 99  # the block keeps its own copy
    @test output(Gain([1 2]), [1.0, 1.0]) == [3]
    @test output(b, U)[1] == 22

    @test_throws "2×3 matrix gain cannot multiply a 2-element vector" Gain(K; size = (2,))
    @test_throws "cannot multiply a scalar" Gain(K; size = ())
    @test_throws "Diagonal" Gain([1, 2])
end

@testset "Integrator" begin
    @test initial_continuous(Integrator()) == [0.0]
    @test initial_continuous(Integrator(5)) == [5.0]
    for x0 in (1.5, [1.0, 2.0, 3.0], M)
        b = Integrator(x0)
        @test check_block(b)
        @test feedthrough(b) == (false,)
        @test inports(b)[1].size == outports(b)[1].size == size(x0)
        @test vec(output(b, zeros(size(x0)))) == vec(collect(x0))
    end
    @test derivative(Integrator(), fill(4.0)) == [4.0]
    @test derivative(Integrator(zeros(2, 2)), M) == vec(M)

    # The starting state must be a copy: the solver will overwrite it.
    b = Integrator([1.0, 2.0])
    initial_continuous(b)[1] = 99
    @test initial_continuous(b) == [1.0, 2.0]
end

@testset "other number types pass through" begin
    third = big(1) / 3
    @test output(Gain(1), fill(third); T = BigFloat)[] == third
    @test output(Integrator(), fill(big(0.0)); x = [third], T = BigFloat)[] == third
    @test derivative(Integrator(), fill(third)) == [third]
end

@testset "evaluation does not allocate" begin
    outputs_bytes(y, b, x, z, u) = @allocated outputs!(y, b, x, z, u, 0.0)
    derivatives_bytes(dx, b, x, z, u) = @allocated derivatives!(dx, b, x, z, u, 0.0)
    for b in (Constant(ones(3)), Gain(ones(3, 3)), Gain(2.0; size = (3,)), Integrator(zeros(3)))
        x, z, y, u = initial_continuous(b), Float64[], (zeros(3),), (ones(3),)
        dx = zero(x)
        outputs_bytes(y, b, x, z, u)
        derivatives_bytes(dx, b, x, z, u)
        @test outputs_bytes(y, b, x, z, u) == 0
        @test derivatives_bytes(dx, b, x, z, u) == 0
    end
end

end
