# SPDX-FileCopyrightText: 2026 Bart van de Lint
# SPDX-License-Identifier: MIT

"""Names the block each reference column of a table block refers into."""
const REFERENCES = Dict(
    (:points, :body) => :bodies,
    (:points, :tube) => :tubes,
    (:segments, :points) => :points,
    (:segments, :material) => :materials,
    (:spanwise_stations, :wing) => :wings,
    (:spanwise_stations, :points) => :points,
    (:pulleys, :segments) => :segments,
    (:tethers, :start_point) => :points,
    (:tethers, :end_point) => :points,
    (:tethers, :segments) => :segments,
    (:winches, :tethers) => :tethers,
    (:winches, :winch_point) => :points,
    (:wings, :canopy_material) => :materials,
    (:wings, :body) => :bodies,
    (:canopy_faces, :wing) => :wings,
    (:canopy_faces, :points) => :points,
    (:tubes, :bodies) => :bodies,
    (:tubes, :material) => :materials,
    (:system_tethers, :material) => :materials,
)

"""
    Metadata(; name, n_points, description="", note="", awesIO_version=AWESIO_VERSION,
             schema="structure_schema.yml", connectivity_sha="", system="", system_sha="")

Build a `Metadata` from one keyword argument per field. An empty `connectivity_sha` stands
for one not yet computed, an empty `system` and `system_sha` for a structure not yet written
beside a system file.
"""
function Metadata(; name, n_points, description="", note="", awesIO_version=AWESIO_VERSION,
                  schema="structure_schema.yml", connectivity_sha="", system="",
                  system_sha="")
    return Metadata(name, description, note, awesIO_version, schema, n_points,
                    connectivity_sha, system, system_sha)
end

"""
    SystemMetadata(; name, description="", note="", awesIO_version=AWESIO_VERSION,
                   schema="system_schema.yml")

Build the metadata of a system document from one keyword argument per field.
"""
function SystemMetadata(; name, description="", note="", awesIO_version=AWESIO_VERSION,
                        schema="system_schema.yml")
    return SystemMetadata(name, description, note, awesIO_version, schema)
end

"""
    SystemDefinition(; metadata, system_metadata, materials, system_tethers, points,
                     segments, spanwise_stations, pulleys, tethers, winches, wings,
                     canopy_faces, bodies, tubes, extras, system_extras)

Build a system definition from its components, every reference resolved to the index of the
component it names, and each tether's unset ends those of its segment chain,
[`tether_ends`](@ref). A `Material` a row gives in place of a name joins `materials`, as
`name_2`, `name_3`, … where its name is taken, unless a row there has its law and
parameters. Absent blocks are empty; `system_metadata` is named as `metadata` where not
given; `extras` and `system_extras` hold what the structure and the system schema do not
name. Refuses a `metadata.n_points` that is not the number of points, and a point riding a
tube that is on a body or held in the world.
"""
function SystemDefinition(; metadata::Metadata,
                          system_metadata=SystemMetadata(; name=metadata.name),
                          extras=OrderedDict{String, Any}(),
                          system_extras=OrderedDict{String, Any}(), components...)
    unknown = setdiff(keys(components), keys(ALL_BLOCKS))
    isempty(unknown) || throw(ArgumentError("no block named $(join(unknown, ", "))"))
    n_points = length(get(components, :points, ()))
    metadata.n_points == n_points ||
        throw(ArgumentError("metadata.n_points is $(metadata.n_points), not $n_points"))
    blocks = collect_materials(NamedTuple{keys(ALL_BLOCKS)}(
        convert(Vector{ALL_BLOCKS[block]}, get(components, block, ALL_BLOCKS[block][]))
        for block in keys(ALL_BLOCKS)))
    for point in blocks.points
        isnothing(point.tube) || isnothing(point.body) && !point.fixed ||
            throw(ArgumentError("point $(point.name) rides a tube, so it is on no body " *
                                "and not held in the world"))
    end
    indices = NamedTuple{keys(ALL_BLOCKS)}(name_indices(blocks[block], block)
                                           for block in keys(ALL_BLOCKS))
    resolved = ([resolve(component, block, indices) for component in blocks[block]]
                for block in keys(ALL_BLOCKS))
    system = SystemDefinition(metadata, system_metadata, resolved..., extras, system_extras)
    for tether in system.tethers
        tether.start_point, tether.end_point = tether_ends(system, tether)
    end
    return system
end

"""Return `blocks` with each `Material` a row gives in place of a name added to `materials`
([`material!`](@ref)) and named instead."""
function collect_materials(blocks)
    materials = copy(blocks.materials)
    named = map(rows -> [name_materials(row, materials) for row in rows], blocks)
    return merge(named, (; materials))
end

"""Return `row` with each `Material` in it named among `materials` ([`material!`](@ref))."""
function name_materials(row::T, materials) where {T <: Component}
    values = [getfield(row, column) for column in fieldnames(T)]
    any(value -> value isa Material, values) || return row
    return T((value isa Material ? material!(materials, value) : value
              for value in values)...)
end

"""
    tether_ends(system::SystemDefinition, tether) -> (start_point, end_point)

Return the two points `tether` of `system` runs between: its own `start_point` and
`end_point` where set, else its first segment's first point and its last segment's second
point.
"""
function tether_ends(system::SystemDefinition, tether)
    (; segments) = system
    return (@something(tether.start_point, segments[first(tether.segments)].points[1]),
            @something(tether.end_point, segments[last(tether.segments)].points[2]))
end

"""Return `component` of `block` with every reference in it an index into `indices`' blocks,
refusing one that does not resolve with the block, the row's name and the column."""
function resolve(component::Component, block::Symbol, indices)
    T = typeof(component)
    row = "$block row $(component.name)"
    return T((resolve_column(getfield(component, column), get(REFERENCES, (block, column),
                             nothing), indices, row, column)
              for column in fieldnames(T))...)
end

"""Return the cell `column` of the row named `row` resolved against `reference`, its refusal
naming `row` and `column`; a model's own columns name themselves."""
function resolve_column(model::M, ::Nothing, indices, row,
                        column) where {M <: AbstractModel}
    references = model_references(M)
    isempty(references) && return model
    return Base.typename(M).wrapper(
        (resolve_column(getfield(model, own), get(references, own, nothing), indices, row,
                        own) for own in model_columns(M))...)
end
function resolve_column(value, reference, indices, row, column)
    try
        return resolve(value, reference, indices)
    catch err
        err isa ArgumentError || rethrow()
        throw(ArgumentError("$row, column $column: $(err.msg)"))
    end
end

"""Return the model cell `value` with each name or index it holds through `reference` as the
index of the row it names."""
function resolve(value, reference, indices)
    return map_references((ref, target) -> reference_index(ref, target, indices), value,
                          reference)
end
"""Return the position in `indices` of the row of `target` the reference `ref` names, a name
or a one-based index, refusing one no row answers to."""
reference_index(name::AbstractString, target, indices) =
    reference_index(Symbol(name), target, indices)
function reference_index(name::Symbol, target, indices)
    haskey(indices[target], name) || throw(ArgumentError("no $target named $name"))
    return indices[target][name]
end
function reference_index(index::Int, target, indices)
    index in 1:length(indices[target]) ||
        throw(ArgumentError("no $target at index $index"))
    return index
end

"""Return `ref`, a name, a one-based index or a list of them, resolved into the row indices
`names` of `block`; `nothing` for `nothing`."""
resolve_index(ref, names, block) = resolve(ref, block, NamedTuple{(block,)}((names,)))

"""
    SystemDefinition(document::AbstractDict, system_document::AbstractDict; strict=true)

Return the system definition a parsed awesIO structure document and the parsed system
document it names describe. A row reads the columns of the model its `model` column
registers; a filled cell in any other column the schema does not name is refused, or with
`strict=false` dropped with a warning. What the schemas do not name is kept as `extras` and
`system_extras`, in the order read. Refuses another major `awesIO_version` than
`AWESIO_VERSION`, warning on another minor one, a `connectivity_sha` that does not describe
the document's own tables, a material name the system lacks, and a tether that disagrees
with the system's ([`check_tethers`](@ref)).
"""
function SystemDefinition(document::AbstractDict, system_document::AbstractDict;
                          strict=true)
    for block in REQUIRED_BLOCKS
        haskey(document, String(block)) || throw(ArgumentError("no $block block"))
    end
    fields = document["metadata"]
    check_version(get(fields, "awesIO_version", nothing))
    metadata = Metadata((to_field(fieldtype(Metadata, field), fields[String(field)])
                         for field in fieldnames(Metadata))...)
    tables = (block => read_table(block, document[String(block)], strict)
              for block in keys(BLOCKS) if haskey(document, String(block)))
    extras = OrderedDict{String, Any}(
        name => block for (name, block) in document
        if name != "metadata" && !haskey(BLOCKS, Symbol(name)))
    system = SystemDefinition(; metadata, extras, read_system(system_document)...,
                              tables...)
    sha = connectivity_sha(system)
    metadata.connectivity_sha == sha || throw(ArgumentError(
        "connectivity_sha $(metadata.connectivity_sha) does not describe the document's " *
        "points, segments, bodies, tubes and canopy faces, whose is $sha"))
    check_tethers(system)
    return system
end

"""Return the keyword arguments of `SystemDefinition` a parsed system `document` gives: its
metadata, materials and tethers, and what else it holds as `system_extras`."""
function read_system(document)
    for block in ("metadata", "materials", "components")
        haskey(document, block) || throw(ArgumentError("no $block block in the system"))
    end
    components = document["components"]
    haskey(components, "tethers") ||
        throw(ArgumentError("no components.tethers in the system"))
    fields = document["metadata"]
    check_version(get(fields, "awesIO_version", nothing))
    system_metadata = SystemMetadata((to_field(fieldtype(SystemMetadata, field),
                                               fields[String(field)])
                                      for field in fieldnames(SystemMetadata))...)
    materials = [Material(; name=row["name"], law=row["law"], parameters=row["parameters"])
                 for row in document["materials"]]
    system_extras = OrderedDict{String, Any}(
        name => block for (name, block) in document
        if !(name in ("metadata", "materials", "components")))
    others = filter(component -> first(component) != "tethers", components)
    isempty(others) || (system_extras["components"] = others)
    system_tethers = read_system_tether.(components["tethers"])
    return (; system_metadata, materials, system_tethers, system_extras)
end

"""Lists the fields of a `SystemTether` a system document nests under its `structure`."""
const TETHER_STRUCTURE = Tuple(setdiff(fieldnames(SystemTether),
                                       (:name, :type, :version, :joints, :model)))

"""Return the `SystemTether` of the parsed tether `row` of a system document, refusing a
`structure` field the schema does not name."""
function read_system_tether(row)
    structure = (Symbol(field) => value for (field, value) in row["structure"])
    unknown = setdiff(first.(structure), TETHER_STRUCTURE)
    isempty(unknown) || throw(ArgumentError(
        "tether $(row["name"]) of the system holds $(join(unknown, ", ")), which is no " *
        "field of a system tether"))
    return SystemTether(; name=row["name"], type=row["type"], version=row["version"],
                        joints=row["joints"], structure...)
end

"""Sets the relative difference allowed between lengths and diameters a writer summed or
printed."""
const TETHER_TOLERANCE = 1e-9

"""
    check_tethers(system::SystemDefinition)

Refuses a tether of `system` its system does not list, a segment of one naming another
material than the system's tether or not repeating its diameter, and rest lengths not
adding up to its length, as the awesIO validator does. A field the system's tether leaves
out states nothing.
"""
function check_tethers(system::SystemDefinition)
    for tether in system.tethers
        name = tether.name
        haskey(system.system_tethers, name) ||
            throw(ArgumentError("tether $name is not in the system"))
        design = system.system_tethers[name]
        segments = [system.segments[index] for index in tether.segments]
        for segment in segments
            isnothing(design.material) || segment.material == design.material ||
                throw(ArgumentError(
                    "tether $name segment $(segment.name) names material " *
                    "$(material_name(system, segment.material)), the system says " *
                    "$(material_name(system, design.material))"))
            isnothing(design.diameter) ||
                !isnothing(segment.diameter) &&
                isapprox(segment.diameter, design.diameter; rtol=TETHER_TOLERANCE) ||
                throw(ArgumentError(
                    "tether $name segment $(segment.name) has diameter " *
                    "$(segment.diameter) m, the system says $(design.diameter) m"))
        end
        total = sum(segment.rest_length for segment in segments; init=0.0)
        isapprox(total, design.length; rtol=TETHER_TOLERANCE) || throw(ArgumentError(
            "tether $name segments add up to $total m, the system says " *
            "$(design.length) m"))
    end
    return nothing
end

"""Return the name of the material `ref` of `system` names, `nothing` for none."""
material_name(system, ref) = isnothing(ref) ? nothing : system.materials[ref].name

"""Applies the `awesIO_version` rule of `SystemDefinition(document)` to `version`."""
function check_version(version)
    version isa AbstractString || throw(ArgumentError(
        "awesIO_version must be a quoted version string, not $(repr(version))"))
    written, ours = VersionNumber(version), VersionNumber(AWESIO_VERSION)
    written.major == ours.major || throw(ArgumentError(
        "awesIO $version is a major version a reader of awesIO $AWESIO_VERSION refuses"))
    written.minor == ours.minor ||
        @warn "Reading an awesIO $version document as awesIO $AWESIO_VERSION"
    return nothing
end

"""
    connectivity_sha(sections...)

Return the lowercase hex SHA-256 of the structure schema's connectivity preimage of
`sections`, each a count and its elements, each element the one-based row numbers it joins.
"""
function connectivity_sha(sections...)
    preimage = IOBuffer()
    for (count, elements) in sections
        print(preimage, count, ';')
        for element in elements
            join(preimage, element, ',')
            print(preimage, ';')
        end
    end
    return bytes2hex(sha256(take!(preimage)))
end

"""
    connectivity_sha(system::SystemDefinition)

Return the `connectivity_sha` of the points and segments, bodies and tubes, and canopy faces
of `system`.
"""
function connectivity_sha(system::SystemDefinition)
    return connectivity_sha(
        (length(system.points), row_numbers(system, :segments, :points)),
        (length(system.bodies), row_numbers(system, :tubes, :bodies)),
        (length(system.canopy_faces), row_numbers(system, :canopy_faces, :points)))
end

"""Return the one-based row numbers each component of `block` refers to in `column`."""
function row_numbers(system, block, column)
    target = REFERENCES[(block, column)]
    names = getfield(system, target).indices
    return [resolve_index(getfield(component, column), names, target)
            for component in getfield(system, block)]
end

"""
    system_sha(path)

Return the lowercase hex SHA-256 of the bytes of the system file at `path`, which a
structure naming that file holds as `metadata.system_sha`.
"""
system_sha(path) = bytes2hex(sha256(read(path)))

"""Return `text` parsed as YAML, its mappings keeping their order."""
parse_yaml(text) = YAML.load(text; dicttype=OrderedDict{String, Any})

"""
    load_structure(path; strict=true)

Return the `SystemDefinition` in the YAML structure document at `path` and the system file
its `metadata.system` names relative to it, read as `from_yaml` reads them. Refuses a
`metadata.system_sha` that is not the [`system_sha`](@ref) of that file.
"""
function load_structure(path; strict=true)
    text = read(path, String)
    metadata = get(parse_yaml(text), "metadata", Dict{String, Any}())
    named = get(metadata, "system", "")
    isempty(named) && throw(ArgumentError("structure $path names no system file"))
    system_path = joinpath(dirname(path), named)
    sha, held = system_sha(system_path), get(metadata, "system_sha", "")
    held == sha || throw(ArgumentError(
        "structure $path holds system_sha $held, but $system_path hashes to $sha"))
    return from_yaml(text, read(system_path, String); strict)
end

"""
    save_structures(system_path, structures::Pair...; name, description="", note="")

Writes the system document of the definitions of `structures`, each `path => definition`,
to `system_path` ([`system_document`](@ref)), then each definition's structure document to
its path, naming that system file relative to it and its [`system_sha`](@ref). Sets each
definition's `metadata.system` and `metadata.system_sha` to what its file holds.
"""
function save_structures(system_path, structures::Pair{<:AbstractString}...; name,
                         description="", note="")
    definitions = [definition for (_, definition) in structures]
    write(system_path, to_yaml(system_document(definitions; name, description, note)))
    sha = system_sha(system_path)
    for (path, definition) in structures
        definition.metadata.system = replace(relpath(system_path, dirname(abspath(path))),
                                             '\\' => '/')
        definition.metadata.system_sha = sha
        write(path, to_yaml(definition))
    end
    return nothing
end

"""
    from_yaml(text, system_text; strict=true)

Return the `SystemDefinition` in the YAML structure document `text` and system document
`system_text`, read as `SystemDefinition(document, system_document; strict)` reads them.
"""
function from_yaml(text::AbstractString, system_text::AbstractString; strict=true)
    return SystemDefinition(parse_yaml(text), parse_yaml(system_text); strict)
end

"""
    from_json(text, system_text; strict=true)

Return the `SystemDefinition` in the JSON structure document `text` and system document
`system_text`, read as `SystemDefinition(document, system_document; strict)` reads them.
"""
function from_json(text::AbstractString, system_text::AbstractString; strict=true)
    return SystemDefinition(JSON.parse(text; dicttype=OrderedDict{String, Any}),
                            JSON.parse(system_text; dicttype=OrderedDict{String, Any});
                            strict)
end

"""
    definition(topology::AbstractString, system::AbstractString; strict=true)

Return the `SystemDefinition` in the JSON structure and system documents a log carries under
the keys `topology` and `system`, read as `from_json` reads them.
"""
function definition(topology::AbstractString, system::AbstractString; strict=true)
    return from_json(topology, system; strict)
end

"""
    definition(log::SysLog; strict=true)

Return the `SystemDefinition` a log loaded by `load_log` carries under its metadata keys
`topology` and `system`.
"""
function definition(log::SysLog; strict=true)
    return definition(log.metadata["topology"], log.metadata["system"]; strict)
end

"""
    save_log(logger::Logger, system::SystemDefinition, name="sim_log", compress=true;
             metadata=Dict{String, String}(), kwargs...)

Call `save_log(logger, name, compress; metadata, kwargs...)` with `system` added to
`metadata` as JSON, its structure document under the key `topology` and its system document
under the key `system`, which `KiteGeometry.definition` reads back.
"""
function KiteUtils.save_log(logger::Logger, system::SystemDefinition, name="sim_log",
                            compress=true; metadata=Dict{String, String}(), kwargs...)
    metadata = merge(metadata, Dict("topology" => to_json(system),
                                    "system" => to_json(system_document(system))))
    return save_log(logger, name, compress; metadata, kwargs...)
end

"""
    to_yaml(system::SystemDefinition)

Return `structure_document(system)` as YAML text.
"""
to_yaml(system::SystemDefinition) = to_yaml(structure_document(system))

"""
    to_json(system::SystemDefinition)
    to_json(document::AbstractDict)

Return `structure_document(system)`, or a structure or system `document`, as JSON text.
"""
to_json(system::SystemDefinition) = to_json(structure_document(system))
to_json(document::AbstractDict) = JSON.json(document; pretty=true)

"""Return the names of the columns of `block` that the schema requires, in order."""
required_columns(block) = fieldnames(BLOCKS[block])[eachindex(UNITS[block])]

"""
    system_document(system::SystemDefinition)
    system_document(definitions::AbstractVector; name, description="", note="")

Return the awesIO system document of `system`: its `system_metadata`, its materials and its
tethers, and its `system_extras`. Given several `definitions`, return one document under the
metadata given, holding the materials and tethers of all of them, each once by name; refuses
a name two of them give different values.
"""
function system_document(system::SystemDefinition)
    fields = system.system_metadata
    return system_document([system]; name=fields.name, description=fields.description,
                           note=fields.note)
end
function system_document(definitions::AbstractVector; name, description="", note="")
    metadata = OrderedDict{String, Any}("name" => name, "description" => description,
                                        "note" => note, "awesIO_version" => AWESIO_VERSION,
                                        "schema" => "system_schema.yml")
    materials = union_by_name("materials", (material_entry(material)
                                            for system in definitions
                                            for material in system.materials))
    tethers = union_by_name("tethers", (tether_entry(system, tether)
                                        for system in definitions
                                        for tether in system.system_tethers))
    document = OrderedDict{String, Any}("metadata" => metadata, "materials" => materials)
    extras = merge(OrderedDict{String, Any}(), (system.system_extras
                                                for system in definitions)...)
    components = OrderedDict{String, Any}("tethers" => tethers)
    merge!(components, get(extras, "components", OrderedDict{String, Any}()))
    document["components"] = components
    for (key, value) in extras
        key == "components" || (document[key] = value)
    end
    return document
end

"""Return the `entries` with a distinct `name`, each once in the order first given; refuses
a name two entries give different values."""
function union_by_name(block, entries)
    union = OrderedDict{String, OrderedDict{String, Any}}()
    for entry in entries
        held = get!(union, entry["name"], entry)
        held == entry || throw(ArgumentError(
            "two definitions give the system's $block a $(entry["name"]) that differs"))
    end
    return collect(values(union))
end

"""Return `material` as an entry of a system document's `materials`."""
function material_entry(material)
    writable(material.parameters) || throw(ArgumentError(
        "materials row $(material.name), column parameters: YAML and JSON cannot write " *
        "$(repr(material.parameters)) back"))
    return OrderedDict{String, Any}("name" => String(material.name), "law" => material.law,
                                    "parameters" => material.parameters)
end

"""Return the system's `tether` of `system` as an entry of a system document's
`components.tethers`, its fields left unset left out."""
function tether_entry(system, tether)
    structure = OrderedDict{String, Any}()
    for field in TETHER_STRUCTURE
        value = getfield(tether, field)
        isnothing(value) && continue
        structure[String(field)] =
            field == :material ? String(material_name(system, value)) : value
    end
    return OrderedDict{String, Any}("name" => String(tether.name), "type" => tether.type,
                                    "version" => tether.version, "joints" => tether.joints,
                                    "structure" => structure)
end

"""Return the components in the `headers`/`units`/`data` table of `block`: the required
columns leading, then optional and model columns by header. Refuses a filled column they do
not read unless `strict` is false, which warns."""
function read_table(block, table, strict)
    T = BLOCKS[block]
    headers = table["headers"]
    units = get(table, "units", nothing)
    columns = required_columns(block)
    n = length(columns)
    length(headers) >= n && Symbol.(headers[1:n]) == collect(columns) ||
        throw(ArgumentError("$block headers must open with $(join(columns, ", "))"))
    !isnothing(units) && length(units) == length(headers) ||
        throw(ArgumentError("$block needs one unit per header"))
    Tuple(units[1:n]) == UNITS[block] ||
        throw(ArgumentError("$block units must open with $(join(UNITS[block], ", "))"))
    for row in table["data"]
        length(row) == length(headers) || throw(ArgumentError(
            "a $block row has $(length(row)) of $(length(headers)) cells"))
    end
    optional = optional_column_indices(block, headers, units)
    open_columns = [index for index in (n + 1):length(headers)
                    if !(index in values(optional))]
    model_column = findfirst(==("model"), headers)
    components = T[]
    unread = OrderedSet{String}()
    for row in table["data"]
        name = isnothing(model_column) ? missing : row[model_column]
        model = row_model(block, name) do M, field, unit
            model_field(M, field, unit, headers, units, row)
        end
        push!(components, T(; zip(columns, row[1:n])...,
                            (field => row[index] for (field, index) in optional)..., model))
        union!(unread, unread_columns(headers[open_columns], row[open_columns], model))
    end
    isempty(unread) && return components
    message = "$block columns $(join(unread, ", ")) name no field of the schema or of a " *
              "registered model"
    strict && throw(ArgumentError(message))
    @warn "$message; dropping them"
    return components
end

"""Return the index of each optional column of `block` among `headers`, refusing one whose
unit is not the schema's."""
function optional_column_indices(block, headers, units)
    indices = Dict{Symbol, Int}()
    for (field, unit) in pairs(OPTIONAL_UNITS[block])
        index = findfirst(==(String(field)), headers)
        isnothing(index) && continue
        units[index] == unit ||
            throw(ArgumentError("the $field column of $block must be in $unit"))
        indices[field] = index
    end
    return indices
end

"""Return the `headers` of the filled `cells` that `model` does not read."""
function unread_columns(headers, cells, model)
    read = model isa NoModel ? () : ("model", String.(model_columns(typeof(model)))...)
    return (header for (header, cell) in zip(headers, cells)
            if !isnothing(cell) && !(header in read))
end

"""Return the `field` of the model `M` in `row`, from the column of that name, unset where
the column is absent. Refuses a column not in the registered `unit`."""
function model_field(M, field, unit, headers, units, row)
    column = findfirst(==(String(field)), headers)
    isnothing(column) && return model_value(M, field, nothing)
    units[column] == unit ||
        throw(ArgumentError("the $field column of model $M must be in $unit"))
    return model_value(M, field, row[column])
end

"""
    structure_document(system::SystemDefinition)

Return the awesIO structure document of `system`, as `SystemDefinition` reads it: references
by name, model columns after the schema's, extra blocks after the schema's, empty optional
blocks and optional columns no row sets off their default left out. Its `awesIO_version` is
`AWESIO_VERSION` and its `connectivity_sha` that of `system`'s own tables, whatever
`system.metadata` holds.
"""
function structure_document(system::SystemDefinition)
    metadata = OrderedDict{String, Any}(String(field) => getfield(system.metadata, field)
                                        for field in fieldnames(Metadata))
    metadata["awesIO_version"] = AWESIO_VERSION
    metadata["connectivity_sha"] = connectivity_sha(system)
    document = OrderedDict{String, Any}("metadata" => metadata)
    for block in keys(BLOCKS)
        rows = getfield(system, block)
        block in REQUIRED_BLOCKS || !isempty(rows) || continue
        document[String(block)] = write_table(system, block, rows)
    end
    return merge!(document, system.extras)
end

"""Return the `headers`/`units`/`data` table of the components `rows` of `block`: the
required columns and the optional columns a row sets off their default, then each column of
a row's model that a row fills, after the `model` column unless every row reads the block's
default model."""
function write_table(system, block, rows)
    filled = [field for field in keys(OPTIONAL_UNITS[block])
              if any(row -> getfield(row, field) != optional_default(block, field), rows)]
    columns = (required_columns(block)..., filled...)
    registrations = [model_registration(block, typeof(row.model)) for row in rows]
    model_units = OrderedDict{String, String}()
    any(!isnothing, registrations) &&
        !all(reads_default.(registrations, block)) && (model_units["model"] = "-")
    for model in unique(filter(!isnothing, registrations))
        for (field, unit) in zip(model_columns(model.type), model.units)
            any(row -> row.model isa model.type && !isnothing(getfield(row.model, field)),
                rows) || continue
            get!(model_units, String(field), unit) == unit || throw(ArgumentError(
                "two $block models give the column $field different units"))
        end
    end
    data = [Any[(document_value(getfield(row, column),
                                get(REFERENCES, (block, column), nothing), system)
                 for column in columns)...,
                (model_cell(row.model, registration, header, system)
                 for header in keys(model_units))...]
            for (row, registration) in zip(rows, registrations)]
    headers = [String.(columns)..., keys(model_units)...]
    for (row, cells) in zip(rows, data), (header, cell) in zip(headers, cells)
        writable(cell) || throw(ArgumentError(
            "$block row $(row.name), column $header: YAML and JSON cannot write " *
            "$(repr(cell)) back"))
    end
    return OrderedDict{String, Any}(
        "headers" => headers,
        "units" => [UNITS[block]..., (OPTIONAL_UNITS[block][field] for field in filled)...,
                    values(model_units)...],
        "data" => data)
end

"""Return whether a document cell holds only numbers, strings, `nothing` and vectors and
tables of them, which YAML and JSON write and read back."""
writable(::Union{Real, AbstractString, Nothing}) = true
writable(cells::AbstractVector) = all(writable, cells)
writable(table::AbstractDict) = all(writable, values(table))
writable(value) = false

"""Return whether a row registered as `registration` reads the default model of `block`."""
function reads_default(registration, block)
    return !isnothing(registration) && registration.name == default_model(block)
end

"""Return the cell of `model` of a row of `system`, registered as `registration`, in the
model column `header`: the registered name for `model`, else the field of that name,
`nothing` where it has none."""
function model_cell(model, registration, header, system)
    header == "model" && return isnothing(registration) ? nothing : registration.name
    column = Symbol(header)
    column in model_columns(typeof(model)) || return nothing
    reference = get(model_references(typeof(model)), column, nothing)
    return document_value(getfield(model, column), reference, system)
end

"""
    document_cell(value)

Return `value` as a cell of a structure document: a number, string or `nothing`, or a vector
or table (an `AbstractDict` with string keys) of these, which the YAML and JSON writers
write. A tool whose model column holds a value of its own type adds a method for that type;
the model's constructor reads the cell back.
"""
document_cell(value) = value
document_cell(name::Symbol) = String(name)
document_cell(values::AbstractVector) = [document_cell(value) for value in Vector(values)]
document_cell(values::Tuple) = document_cell(collect(values))
document_cell(rows::StaticMatrix) = [collect(row) for row in eachrow(rows)]

"""Return the model cell `value` as a structure document writes it, each reference it holds
through `reference` by name."""
function document_value(value, reference, system)
    return document_cell(map_references(
        (ref, target) -> reference_name(ref, target, system), value, reference))
end

"""Return the name of the row of `target` in `system` the reference `ref` names."""
reference_name(index::Int, target, system) = getfield(system, target)[index].name
reference_name(name, target, system) = name
