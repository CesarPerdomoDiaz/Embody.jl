using WaterBlocks, Embody, Test

@testset "WaterBlocks" begin
    @testset "the blocks follow the rules of Embody" begin
        @test check_block(Tank())
        @test check_block(Valve())
        @test_throws "must be positive" Tank(area = 0)
    end

    # A tank that empties through a valve.
    model = Model("tank")
    add!(model, "supply", Constant(0))
    add!(model, "tank", Tank(area = 0.5, level = 1))
    add!(model, "valve", Valve(opening = 0.001))
    add!(model, "level", Outport())
    connect!(model, "supply.out" => "tank.inflow")
    connect!(model, "tank.level" => "valve.level")
    connect!(model, "valve.flow" => "tank.outflow")
    connect!(model, "tank.level" => "level.in")
    out = simulate(model; stop = 100)

    @testset "the level agrees with the exact solution" begin
        # The square root of the level falls evenly.
        exact_m(t) = (1 - 0.001 * sqrt(2 * 9.80665) / (2 * 0.5) * t)^2
        @test out["level"] ≈ exact_m.(out.time) rtol = 1e-5
    end

    @testset "a model file keeps the blocks and their settings" begin
        path = joinpath(mktempdir(), "tank.toml")
        save_model(path, model)
        @test simulate(load_model(path); stop = 100)["level"] == out["level"]
    end
end
