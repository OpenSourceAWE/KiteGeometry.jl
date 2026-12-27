# SPDX-FileCopyrightText: 2026 Bart van de Lint
# SPDX-License-Identifier: MIT

@testset "the readme example places, saves and reloads its kite" begin
    readme = read(joinpath(@__DIR__, "..", "README.md"), String)
    example = only(match(r"```julia\n(.*?)```"s, readme).captures)
    system = cd(() -> include_string(Module(), example), mktempdir())
    @test system.points[:kite].pos_ENU ≈ [50, 0, 100 * sind(60)]
end
