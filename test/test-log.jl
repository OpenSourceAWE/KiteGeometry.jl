# SPDX-FileCopyrightText: 2026 Bart van de Lint
# SPDX-License-Identifier: MIT

using KiteUtils: Logger, SysState, load_log, log!, save_log

include("helpers.jl")

@testset "a log saved with a system definition reads it back" begin
    with_v3_models() do
        system = load_structure(FIXTURE)
        logger = Logger(3, 2)
        log!(logger, SysState(3))
        path = mktempdir()
        save_log(logger, system, "topology"; path, metadata=Dict("note" => "kept"))
        log = load_log("topology"; path)
        @test structure_document(KiteGeometry.definition(log)) == structure_document(system)
        @test log.metadata["note"] == "kept"
    end
end
