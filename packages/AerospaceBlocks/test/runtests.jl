using AerospaceBlocks, Embody, Test

@testset "AerospaceBlocks" begin
    include("test_environment.jl")
    include("test_links.jl")

    @testset "a model file keeps the blocks and their settings" begin
        model = Model("t")
        add!(model, "gravity", Gravity("inverse_square"))
        add!(model, "air", Atmosphere(temperature_offset = 10))
        add!(model, "view", FlightGear(47, 8; port = 5873))
        add!(model, "controls", FlightGearControls(5874))
        add!(model, "pilot", ArduPilot(0.01; port = 9010, channels = 3, output = "scaled", wait = 5))
        path = joinpath(mktempdir(), "model.toml")
        save_model(path, model)
        @test load_model(path).blocks == model.blocks
        @test occursin("type = \"AerospaceBlocks.Atmosphere\"", read(path, String))
    end

    @testset "the example" begin
        example = Module(:Example)
        redirect_stdout(() -> Base.include(example, joinpath(@__DIR__, "..", "examples", "falling_body.jl")), devnull)
        result(name) = Base.invokelatest(getglobal, example, name)
        # The speed at which the drag equals the weight.
        balance_mps = sqrt(2 * 80 * 9.80 / (1.225 * exp(-result(:out)["altitude"][end] / 9500) * 0.7))
        @test result(:out)["speed"][end] ≈ balance_mps rtol = 0.03
        @test result(:fastest_mps) > 1.4 * result(:out)["speed"][end]
    end
end
