"""
Blocks of Embody for aircraft: the air and the gravity around them, and links to FlightGear and ArduPilot.
"""
module AerospaceBlocks

using Embody
import Geodesy, ISAtmosphere, JSON
using Sockets: UDPSocket
import Embody: LinkBlock, close_link, condition_count, conditions!, initial_discrete, inports, open_link,
               outports, outputs!, receive!, send!
using Embody: close_udp, find_address, latest, listen_on, send_back, send_packet

export Atmosphere, Gravity, FlightGear, FlightGearControls, ArduPilot

include("environment.jl")
include("links.jl")

whole(value) = value isa Integer ? value : throw(ArgumentError("expected a whole number"))
function rate_setting(default = 0.02)
    Setting("period", :number, default, "Seconds between samples"; label = "Sample time (s)")
end
function port_setting(default)
    Setting("port", :number, default, "Of UDP, from 1 to 65535"; label = "Port")
end

# Julia calls this whenever the package is loaded. From then on, the editor and model files know the blocks.
function __init__()
    register_block!(
        Gravity; category = "Flight", summary = "The acceleration of gravity at an altitude",
        settings = [Setting("model", :choice, "wgs84",
            "wgs84 also needs the latitude in radians; inverse_square is for a round Earth";
            label = "Model", options = GRAVITIES)],
        build = Gravity, values = block -> (string(block.model),))

    register_block!(Atmosphere; category = "Flight",
        summary = "Density, pressure, temperature and speed of sound of the standard atmosphere, up to 84.8 km",
        settings = [Setting("temperature_offset", :number, 0.0,
            "Added to the standard temperature, such as 15 for a hot day"; label = "Temperature offset (K)")],
        build = offset -> Atmosphere(; temperature_offset = offset), values = block -> (block.temperature_offset,))

    register_block!(
        FlightGear; category = "Flight", summary = "Shows the aircraft in 3D in FlightGear",
        settings = [
            Setting("latitude", :number, 37.6189,
                "Of the point north = 0, east = 0, in degrees"; label = "Latitude"),
            Setting("longitude", :number, -122.375,
                "In degrees, negative to the west"; label = "Longitude"),
            Setting("address", :text, "127.0.0.1", "127.0.0.1 is this computer"; label = "Address"), port_setting(5500), rate_setting()],
        build = (latitude, longitude, address, port, period) -> FlightGear(
            latitude, longitude; address, port = whole(port), period),
        values = block -> (block.latitude, block.longitude, block.address,
            block.port, Float64(block.rate.period)))

    register_block!(FlightGearControls; category = "Flight",
        summary = "The controls that a pilot moves in FlightGear",
        settings = [port_setting(5501), rate_setting()],
        build = (port, period) -> FlightGearControls(whole(port); period),
        values = block -> (block.port, Float64(block.rate.period)))

    register_block!(ArduPilot; category = "Flight",
        summary = "Lets ArduPilot's simulator (SITL) fly the model",
        settings = [
            Setting(
                "channels", :number, 8, "How many servo outputs to use"; label = "Channels"),
            Setting("output", :choice, "pwm", "pwm: 1000 to 2000 µs. scaled: -1 to 1";
                label = "Output", options = SERVO_OUTPUTS),
            rate_setting(0.0025), port_setting(9002),
            Setting("wait", :number, 60.0, "Before the run gives up";
                label = "Seconds to wait for ArduPilot"),
            Setting("address", :text, "0.0.0.0",
                "Where to listen; 127.0.0.1 for this computer only";
                label = "Address")],
        build = (channels, output, period, port, wait, address) -> ArduPilot(
            period; channels = whole(channels), output, port = whole(port), wait, address),
        values = block -> (block.channels, block.scaled ? "scaled" : "pwm",
            Float64(block.rate.period), block.port, block.wait, block.address))
    return nothing
end

end
