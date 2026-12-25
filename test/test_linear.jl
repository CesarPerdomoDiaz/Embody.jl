module LinearTests

using JuliaLink, Test
using JuliaLink: feedthrough, initial_continuous, outports, inports, outputs!, derivatives!

function response(block; stop = 5, kw...)
    m = Model("test")
    add!(m, "u", Step(time = 1))
    add!(m, "g", block)
    connect!(m, "u.out" => "g.in")
    r = simulate(m; stop, reltol = 1e-9, abstol = 1e-11, kw...)
    return r.time, r["g.out"]
end
since(t) = max(t - 1, 0.0)  # time since the step

@testset "step responses match exact solutions" begin
    t, y = response(TransferFunction(3, [0.5, 1]))
    @test y ≈ (@. 3 * (1 - exp(-2 * since(t)))) atol = 1e-7

    # Underdamped second order: natural frequency 3, damping 0.2.
    w, d = 3.0, 0.2
    wd = w * sqrt(1 - d^2)
    t, y = response(TransferFunction([w^2], [1, 2d * w, w^2]))
    @test y ≈ (@. 1 - exp(-d * w * since(t)) * (cos(wd * since(t)) + d * w / wd * sin(wd * since(t)))) atol = 1e-7

    # A zero, and a leading coefficient other than 1: (4s + 2) / (2s² + 6s + 4).
    t, y = response(TransferFunction([4, 2], [2, 6, 4]))
    @test y ≈ (@. 0.5 + exp(-since(t)) - 1.5 * exp(-2 * since(t))) atol = 1e-7

    # Equal orders pass the step straight through: (s + 2) / (s + 1).
    t, y = response(TransferFunction([1, 2], [1, 1]))
    after = [k for k in eachindex(t) if t[k] > 1]
    @test y[after] ≈ [2 - exp(-since(s)) for s in t[after]] atol = 1e-7
end

@testset "structure" begin
    @test feedthrough(TransferFunction([1], [1, 1])) == (false,)
    @test feedthrough(TransferFunction([1, 0], [1, 1])) == (true,)
    @test length(initial_continuous(TransferFunction([1], [1, 2, 3, 4]))) == 3
    @test isempty(initial_continuous(TransferFunction([2], [4])))
    @test response(TransferFunction([2], [4]))[2][end] == 0.5
    # Leading zeros do not count towards the order.
    @test length(initial_continuous(TransferFunction([0, 0, 1], [0, 1, 1]))) == 1
    for b in (TransferFunction([1], [1, 1]), TransferFunction([1, 0], [1, 1]), TransferFunction(0, [1, 2]))
        @test check_block(b)
    end
end

@testset "errors" begin
    @test_throws "higher order (2) than the denominator (1)" TransferFunction([1, 0, 0], [1, 1])
    @test_throws "denominator is zero" TransferFunction([1], [0, 0])
    @test_throws "at least one coefficient" TransferFunction(Float64[], [1])
    @test_throws "at least one coefficient" TransferFunction([1], Float64[])
    @test_throws "finite" TransferFunction([1], [1, NaN])
end

@testset "evaluation does not allocate" begin
    outputs_bytes(y, b, x, z, u) = @allocated outputs!(y, b, x, z, u, 0.0)
    derivatives_bytes(dx, b, x, z, u) = @allocated derivatives!(dx, b, x, z, u, 0.0)
    b = TransferFunction([1, 2, 3], [4, 5, 6])
    x, z, y, u = zeros(2), Float64[], (fill(0.0),), (fill(1.0),)
    dx = zero(x)
    outputs_bytes(y, b, x, z, u); derivatives_bytes(dx, b, x, z, u)
    @test outputs_bytes(y, b, x, z, u) == 0
    @test derivatives_bytes(dx, b, x, z, u) == 0
end

end
