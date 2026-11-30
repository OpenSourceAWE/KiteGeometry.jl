# SPDX-FileCopyrightText: 2026 Bart van de Lint
# SPDX-License-Identifier: MIT

"""The block each reference column of a table block refers into."""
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
)

"""
    Metadata(; name, n_points, description="", note="", awesIO_version=AWESIO_VERSION,
             schema="structure_schema.yml", connectivity_sha="")

Metadata from one keyword argument per field. An empty `connectivity_sha` stands for one not
yet computed.
"""
function Metadata(; name, n_points, description="", note="", awesIO_version=AWESIO_VERSION,
                  schema="structure_schema.yml", connectivity_sha="")
    return Metadata(name, description, note, awesIO_version, schema, n_points,
                    connectivity_sha)
end

"""
    SystemDefinition(; metadata, materials, points, segments, spanwise_stations, pulleys,
                     tethers, winches, wings, canopy_faces, bodies, tubes, extras)

A system definition from its components, every reference resolved to the index of the
component it names, and each tether's unset ends those of its segment chain,
[`tether_ends`](@ref). A `Material` a row gives in place of a name joins `materials`, as
`name_2`, `name_3`, … where its name is taken, unless a row there has its law and
parameters. Absent blocks are empty; `extras` holds the blocks the schema does not name.
Refuses a `metadata.n_points` that is not the number of points, and a point
riding a tube that is on a body or held in the world.
"""
function SystemDefinition(; metadata::Metadata, extras=OrderedDict{String, Any}(),
                          components...)
    unknown = setdiff(keys(components), keys(BLOCKS))
    isempty(unknown) || throw(ArgumentError("no block named $(join(unknown, ", "))"))
    n_points = length(get(components, :points, ()))
    metadata.n_points == n_points ||
        throw(ArgumentError("metadata.n_points is $(metadata.n_points), not $n_points"))
    blocks = collect_materials(NamedTuple{keys(BLOCKS)}(
        convert(Vector{BLOCKS[block]}, get(components, block, BLOCKS[block][]))
        for block in keys(BLOCKS)))
    for point in blocks.points
        isnothing(point.tube) || isnothing(point.body) && !point.fixed ||
            throw(ArgumentError("point $(point.name) rides a tube, so it is on no body " *
                                "and not held in the world"))
    end
    indices = NamedTuple{keys(BLOCKS)}(name_indices(blocks[block], block)
                                       for block in keys(BLOCKS))
    resolved = ([resolve(component, block, indices) for component in blocks[block]]
                for block in keys(BLOCKS))
    system = SystemDefinition(metadata, resolved..., extras)
    for tether in system.tethers
        tether.start_point, tether.end_point = tether_ends(system, tether)
    end
    return system
end

"""`blocks` with each `Material` a row gives in place of a name added to `materials`
([`material!`](@ref)) and named instead."""
function collect_materials(blocks)
    materials = copy(blocks.materials)
    named = map(rows -> [name_materials(row, materials) for row in rows], blocks)
    return merge(named, (; materials))
end

"""`row` with each `Material` in it named among `materials` ([`material!`](@ref))."""
function name_materials(row::T, materials) where {T <: Component}
    values = [getfield(row, column) for column in fieldnames(T)]
    any(value -> value isa Material, values) || return row
    return T((value isa Material ? material!(materials, value) : value
              for value in values)...)
end

"""
    tether_ends(system::SystemDefinition, tether) -> (start_point, end_point)

The two points `tether` of `system` runs between: its own `start_point` and `end_point`
where set, else its first segment's first point and its last segment's second point.
"""
function tether_ends(system::SystemDefinition, tether)
    (; segments) = system
    return (@something(tether.start_point, segments[first(tether.segments)].points[1]),
            @something(tether.end_point, segments[last(tether.segments)].points[2]))
end

"""`component` of `block` with every reference in it an index into `indices`' blocks,
refusing one that does not resolve with the block, the row's name and the column."""
function resolve(component::Component, block::Symbol, indices)
    T = typeof(component)
    row = "$block row $(component.name)"
    return T((resolve_column(getfield(component, column), get(REFERENCES, (block, column),
                             nothing), indices, row, column)
              for column in fieldnames(T))...)
end

"""The cell `column` of the row named `row` resolved against `reference`, its refusal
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
resolve(value, ::Nothing, indices) = value
resolve(::Nothing, ::Symbol, indices) = nothing
resolve(::Nothing, ::WeightedRefs, indices) = nothing
resolve(::Nothing, ::Tuple, indices) = nothing
function resolve(refs::Union{Tuple, Vector}, target::Symbol, indices)
    return resolve.(refs, target, (indices,))
end
function resolve(name::AbstractString, target::Symbol, indices)
    return resolve(Symbol(name), target, indices)
end
function resolve(name::Symbol, target::Symbol, indices)
    haskey(indices[target], name) || throw(ArgumentError("no $target named $name"))
    return indices[target][name]
end
function resolve(index::Int, target::Symbol, indices)
    index in 1:length(indices[target]) ||
        throw(ArgumentError("no $target at index $index"))
    return index
end
function resolve(value, refs::WeightedRefs, indices)
    return map_weighted(ref -> resolve(ref, refs.block, indices), value)
end
function resolve(value, references::Tuple, indices)
    return [resolve(cell, reference, indices)
            for (cell, reference) in zip_references(value, references)]
end

"""The cells of the list `value` paired with the `references` that give their shapes,
refusing a list of another length."""
function zip_references(value, references)
    length(value) == length(references) ||
        throw(ArgumentError("$value must hold $(length(references)) references"))
    return zip(value, references)
end

"""
    SystemDefinition(document::AbstractDict; strict=true)

The system definition a parsed awesIO structure document describes. A row reads the columns
of the model its `model` column registers; a filled cell in any other column the schema does
not name is refused, or with `strict=false` dropped with a warning. The blocks the schema
does not name are kept as `extras`, in the order read. Refuses another major
`awesIO_version` than `AWESIO_VERSION`, warning on another minor one, and a
`connectivity_sha` that does not describe the document's own tables.
"""
function SystemDefinition(document::AbstractDict; strict=true)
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
    system = SystemDefinition(; metadata, extras, tables...)
    sha = connectivity_sha(system)
    metadata.connectivity_sha == sha || throw(ArgumentError(
        "connectivity_sha $(metadata.connectivity_sha) does not describe the document's " *
        "points, segments, bodies, tubes and canopy faces, whose is $sha"))
    return system
end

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

Lowercase hex SHA-256 of the structure schema's connectivity preimage of `sections`, each a
count and its elements, each element the one-based row numbers it joins.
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

The `connectivity_sha` of the points and segments, bodies and tubes, and canopy faces of
`system`.
"""
function connectivity_sha(system::SystemDefinition)
    return connectivity_sha(
        (length(system.points), row_numbers(system, :segments, :points)),
        (length(system.bodies), row_numbers(system, :tubes, :bodies)),
        (length(system.canopy_faces), row_numbers(system, :canopy_faces, :points)))
end

"""The one-based row numbers each component of `block` refers to in `column`."""
function row_numbers(system, block, column)
    target = REFERENCES[(block, column)]
    rows = getfield(system, target)
    return [row_number.(getfield(component, column), (rows,), target)
            for component in getfield(system, block)]
end
row_number(index::Int, rows, target) = index
function row_number(name::Symbol, rows, target)
    index = get(name_indices(rows), name, nothing)
    isnothing(index) && throw(ArgumentError("no $target named $name"))
    return index
end

"""
    load_structure(path; strict=true)

The `SystemDefinition` in the YAML structure document at `path`, read as `from_yaml` reads
it.
"""
load_structure(path; strict=true) = from_yaml(read(path, String); strict)

"""
    from_yaml(text; strict=true)

The `SystemDefinition` in the YAML structure document `text`, read as
`SystemDefinition(document; strict)` reads it.
"""
function from_yaml(text::AbstractString; strict=true)
    return SystemDefinition(YAML.load(text; dicttype=OrderedDict{String, Any}); strict)
end

"""
    from_json(text; strict=true)

The `SystemDefinition` in the JSON structure document `text`, read as
`SystemDefinition(document; strict)` reads it.
"""
function from_json(text::AbstractString; strict=true)
    return SystemDefinition(JSON.parse(text; dicttype=OrderedDict{String, Any}); strict)
end

"""
    definition(topology::AbstractString; strict=true)

The `SystemDefinition` in the JSON structure document a log carries under the key
`topology`, read as `from_json` reads it.
"""
definition(topology::AbstractString; strict=true) = from_json(topology; strict)

"""
    definition(log::SysLog; strict=true)

The `SystemDefinition` a log loaded by `load_log` carries under its metadata key
`topology`.
"""
definition(log::SysLog; strict=true) = definition(log.metadata["topology"]; strict)

"""
    save_log(logger::Logger, system::SystemDefinition, name="sim_log", compress=true;
             metadata=Dict{String, String}(), kwargs...)

`save_log(logger, name, compress; metadata, kwargs...)` with `system` added to
`metadata` as JSON under the key `topology`, which `KiteGeometry.definition` reads back.
"""
function KiteUtils.save_log(logger::Logger, system::SystemDefinition, name="sim_log",
                            compress=true; metadata=Dict{String, String}(), kwargs...)
    metadata = merge(metadata, Dict("topology" => to_json(system)))
    return save_log(logger, name, compress; metadata, kwargs...)
end

"""
    to_yaml(system::SystemDefinition)

`structure_document(system)` as YAML text.
"""
to_yaml(system::SystemDefinition) = YAML.write(structure_document(system))

"""
    to_json(system::SystemDefinition)

`structure_document(system)` as JSON text.
"""
to_json(system::SystemDefinition) = JSON.json(structure_document(system); pretty=true)

"""The names of the columns of `block` that the schema requires, in order."""
required_columns(block) = fieldnames(BLOCKS[block])[eachindex(UNITS[block])]

"""The components in the `headers`/`units`/`data` table of `block`: the required columns
leading, then optional and model columns by header. Refuses a filled column they do not read
unless `strict` is false, which warns."""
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

"""The index of each optional column of `block` among `headers`, refusing one whose unit
is not the schema's."""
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

"""The `headers` of the filled `cells` that `model` does not read."""
function unread_columns(headers, cells, model)
    read = model isa NoModel ? () : ("model", String.(model_columns(typeof(model)))...)
    return (header for (header, cell) in zip(headers, cells)
            if !isnothing(cell) && !(header in read))
end

"""The `field` of the model `M` in `row`, from the column of that name, unset where the
column is absent. Refuses a column not in the registered `unit`."""
function model_field(M, field, unit, headers, units, row)
    column = findfirst(==(String(field)), headers)
    isnothing(column) && return model_value(M, field, nothing)
    units[column] == unit ||
        throw(ArgumentError("the $field column of model $M must be in $unit"))
    return model_value(M, field, row[column])
end

"""
    structure_document(system::SystemDefinition)

The awesIO structure document of `system`, as `SystemDefinition` reads it: references by
name, model columns after the schema's, extra blocks after the schema's, empty optional
blocks and optional columns no row sets off their default left out. Its `awesIO_version`
is `AWESIO_VERSION` and its `connectivity_sha` that of `system`'s own tables, whatever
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

"""The `headers`/`units`/`data` table of the components `rows` of `block`: the required
columns and the optional columns a row sets off their default, then each column of a row's
model that a row fills, after the `model` column unless every row reads the block's default
model."""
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

"""Whether a document cell holds only numbers, strings, `nothing` and vectors and tables of
them, which YAML and JSON write and read back."""
writable(::Union{Real, AbstractString, Nothing}) = true
writable(cells::AbstractVector) = all(writable, cells)
writable(table::AbstractDict) = all(writable, values(table))
writable(value) = false

"""Whether a row registered as `registration` reads the default model of `block`."""
function reads_default(registration, block)
    return !isnothing(registration) && registration.name == default_model(block)
end

"""The cell of `model` of a row of `system`, registered as `registration`, in the model
column `header`: the registered name for `model`, else the field of that name, `nothing`
where it has none."""
function model_cell(model, registration, header, system)
    header == "model" && return isnothing(registration) ? nothing : registration.name
    column = Symbol(header)
    column in model_columns(typeof(model)) || return nothing
    reference = get(model_references(typeof(model)), column, nothing)
    return document_value(getfield(model, column), reference, system)
end

"""
    document_cell(value)

`value` as a cell of a structure document: a number, string or `nothing`, or a vector or
table (an `AbstractDict` with string keys) of these, which the YAML and JSON writers write.
A tool whose model column holds a value of its own type adds a method for that type; the
model's constructor reads the cell back.
"""
document_cell(value) = value
document_cell(name::Symbol) = String(name)
document_cell(values::AbstractVector) = [document_cell(value) for value in Vector(values)]
document_cell(rows::StaticMatrix) = [collect(row) for row in eachrow(rows)]

"""`value` as a structure document writes it, a reference into `target` by name."""
document_value(value, ::Nothing, system) = document_cell(value)
document_value(::Nothing, ::Symbol, system) = nothing
document_value(::Nothing, ::WeightedRefs, system) = nothing
document_value(::Nothing, ::Tuple, system) = nothing
function document_value(index::Int, target::Symbol, system)
    return String(getfield(system, target)[index].name)
end
document_value(name::Union{Symbol, AbstractString}, target::Symbol, system) = String(name)
function document_value(refs::Union{Tuple, Vector}, target::Symbol, system)
    return [document_value(ref, target, system) for ref in refs]
end
function document_value(value, refs::WeightedRefs, system)
    return map_weighted(ref -> document_value(ref, refs.block, system), value)
end
function document_value(value, references::Tuple, system)
    return [document_value(cell, reference, system)
            for (cell, reference) in zip_references(value, references)]
end
