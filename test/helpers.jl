# SPDX-FileCopyrightText: 2026 Bart van de Lint
# SPDX-License-Identifier: MIT

using KiteUtils: Settings, set_data_path
using OrderedCollections: OrderedDict
using YAML

KITE = joinpath(@__DIR__, "data", "2plate_kite")
V3_SYSTEM = joinpath(@__DIR__, "data", "system_config", "v3_system.yml")
FIXTURE = joinpath(@__DIR__, "data", "structure", "v3_beam_structure.yml")
FIXTURES = (FIXTURE, joinpath(@__DIR__, "data", "structure", "v3_psm_structure.yml"))


"""The system document both vendored V3 structures name."""
v3_system_document() = YAML.load_file(V3_SYSTEM; dicttype=OrderedDict{String, Any})

"""The definition a parsed V3 structure `document` describes with the V3 system."""
read_document(document; strict=true) =
    SystemDefinition(document, v3_system_document(); strict)

"""`system` with its structure and system documents saved to a temporary directory, as
`save_structures` sets its metadata to name that system file."""
function saved!(system)
    directory = mktempdir()
    save_structures(joinpath(directory, "system.yml"),
                    joinpath(directory, "structure.yml") => system; name="saved")
    return system
end

"""`system` written to YAML, its system document beside it, and read back."""
yaml_round_trip(system) = from_yaml(to_yaml(system), to_yaml(system_document(system)))

"""`system` written to JSON, its system document beside it, and read back."""
json_round_trip(system) = from_json(to_json(system), to_json(system_document(system)))

"""The settings the kite in `directory` is authored against."""
function kite_settings(directory=KITE)
    set_data_path(directory)
    return Settings("system.yaml")
end

"""An authoring block of the columns `headers`, one row per `rows`."""
function table(headers, rows...)
    return OrderedDict{String, Any}("headers" => headers,
                                    "data" => [collect(Any, row) for row in rows])
end

"""Whether the poses `a` and `b` agree to `atol`."""
function poses_agree(a, b; atol=1e-9)
    return all(isapprox.(a.pos, b.pos; atol)) &&
           all(isapprox.(a.body_pos, b.body_pos; atol)) &&
           all(isapprox.(a.body_R, b.body_R; atol))
end

"""Take back the model registered for `block` under `name`, and its default."""
function unregister_model!(block, name)
    delete!(KiteGeometry.MODELS, (block, name))
    get(KiteGeometry.DEFAULT_MODELS, block, nothing) == name &&
        delete!(KiteGeometry.DEFAULT_MODELS, block)
end

"""The name SymbolicAWEModels registers its default model of each block the V3 structures
give columns of under."""
SAM_MODELS = (points="sam_point", segments="spring", spanwise_stations="sam_station",
              pulleys="sam_pulley", winches="sam_winch", wings="sam_wing",
              bodies="sam_body", tubes="timoshenko")

"""The columns, each `name => unit`, the V3 structures carry in `block` beyond its own
fields, in the order each of them carries them."""
function v3_model_columns(block)
    columns = Pair{String, String}[]
    for path in FIXTURES
        table = get(YAML.load_file(path), String(block), nothing)
        isnothing(table) && continue
        previous = 0
        for (header, unit) in zip(table["headers"], table["units"])
            Symbol(header) in fieldnames(KiteGeometry.BLOCKS[block]) && continue
            index = findfirst(column -> first(column) == header, columns)
            if isnothing(index)
                index = previous + 1
                insert!(columns, index, header => unit)
            end
            previous = index
        end
    end
    return columns
end

"""The name of the stand-in for SymbolicAWEModels' default model of `block`."""
v3_model_name(block) = Symbol(:V3, join(uppercasefirst.(split(String(block), '_'))))

# A stand-in per block, a field of any type per column the V3 structures carry beyond the
# block's own.
for block in keys(SAM_MODELS)
    fields = (:($(Symbol(column))::Any) for (column, _) in v3_model_columns(block))
    @eval struct $(v3_model_name(block)) <: AbstractModel
        $(fields...)
    end
end

"""Registers the stand-ins of `blocks` as SymbolicAWEModels' default models."""
function register_v3_models!(blocks=keys(SAM_MODELS))
    for block in blocks
        M = getfield(@__MODULE__, v3_model_name(block))
        register_model!(block, SAM_MODELS[block], M, last.(v3_model_columns(block));
                        default=true)
    end
end

"""Takes back what `register_v3_models!(blocks)` registered."""
unregister_v3_models!(blocks=keys(SAM_MODELS)) =
    foreach(block -> unregister_model!(block, SAM_MODELS[block]), blocks)

"""`f()` with the V3 stand-ins of SymbolicAWEModels' models of `blocks` registered."""
function with_v3_models(f, blocks=keys(SAM_MODELS))
    register_v3_models!(blocks)
    try
        return f()
    finally
        unregister_v3_models!(blocks)
    end
end

"""SAM's pulley columns, each optional: a stand-in for the default pulley model SAM
registers."""
struct SamPulley <: AbstractModel
    type::Union{Nothing, String}
    efficiency::Union{Nothing, Float64}
end

"""`f()` with `M` registered as the default model `name` of `block`, its columns in
`units`."""
function with_default_model(f, block, name, M, units)
    register_model!(block, name, M, units; default=true)
    try
        return f()
    finally
        unregister_model!(block, name)
    end
end

"""SAM's segment spring, each column optional and as authored: a stand-in for the default
segment model SAM registers."""
struct SamSpring <: AbstractModel
    unit_damping::Union{Nothing, Float64}
    damping_per_stiffness::Union{Nothing, Float64}
    compression_frac::Union{Nothing, Float64}
    compression_damping_frac::Union{Nothing, Float64}
end

"""The units of the columns of `SamSpring`."""
SPRING_UNITS = ("N*s", "s", "-", "-")
