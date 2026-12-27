# SPDX-FileCopyrightText: 2026 Bart van de Lint
# SPDX-License-Identifier: MIT

"""
    AbstractModel

`AbstractModel` is the supertype of the models `M` of a component `T{M}`: the parameters a
tool attaches to a row through the model its `model` column names, one field per extra
column.
"""
abstract type AbstractModel end

"""
    NoModel <: AbstractModel

`NoModel` is the model of a component whose `model` column is absent or names no registered
model.
"""
struct NoModel <: AbstractModel end

"""Holds each registered model: its type and the unit of each of its columns, in field
order."""
const MODELS = Dict{Tuple{Symbol, String},
                    @NamedTuple{type::Type{<:AbstractModel}, units::Vector{String}}}()

"""Names the model each block's rows read where its table has no `model` column."""
const DEFAULT_MODELS = Dict{Symbol, String}()

"""
    model_columns(M)

Return the fields of the model type `M` that are columns of a document, in order: all of
them unless `M` adds a method naming fewer. An `M` with fields that are no column is built
from its columns alone, `M(columns...)`.
"""
model_columns(M::Type{<:AbstractModel}) = fieldnames(M)

"""
    WeightedRefs(block)

Describes reference points into `block` as a model column holds them: one reference, a list
of references, or a list of `[reference, weight]` pairs.
"""
struct WeightedRefs
    block::Symbol
end

"""
    model_references(M)

Return the columns of the model type `M` that refer to rows, as a `NamedTuple` of `column =>
reference`: a block's name for a reference or a list of them, a [`WeightedRefs`](@ref), or a
tuple of these for a list holding one of each. A document gives them by name and a
`SystemDefinition` holds them as indices, as it does the schema's references. There are none
unless `M` adds a method.
"""
model_references(::Type{<:AbstractModel}) = (;)

"""Return `f` applied to each reference of the reference points `value`, keeping its shape
and weights."""
function map_weighted(f, value)
    value isa AbstractVector || return f(value)
    first(value) isa AbstractVector || return f.(value)
    return [Any[f(ref), weight] for (ref, weight) in value]
end

"""Return the model cell `value` with each reference it holds through `reference`
([`model_references`](@ref)) replaced by `f(ref, target)`, `target` being the block it
refers into; a list of references keeps its `Tuple` or `Vector`."""
function map_references(f, value, reference)
    (isnothing(value) || isnothing(reference)) && return value
    reference isa WeightedRefs && return map_weighted(ref -> f(ref, reference.block), value)
    if reference isa Tuple
        return [map_references(f, cell, cell_reference)
                for (cell, cell_reference) in zip_references(value, reference)]
    end
    value isa Union{Tuple, AbstractVector} || return f(value, reference)
    return map(ref -> f(ref, reference), value)
end

"""Return the cells of the list `value` paired with the `references` that give their shapes,
refusing a list of another length."""
function zip_references(value, references)
    length(value) == length(references) ||
        throw(ArgumentError("$value must hold $(length(references)) references"))
    return zip(value, references)
end

"""Return the indices of the rows of `block` the model cell `value` names through
`reference` ([`model_references`](@ref))."""
function referenced_rows(value, reference, block)
    rows = Int[]
    map_references((index, target) -> target == block && push!(rows, index), value,
                   reference)
    return rows
end

"""
    register_model!(block, name, M, units; default=false)

Make a row of `block` whose `model` column reads `name` carry an `M`, built from the columns
named after the [`model_columns`](@ref) of `M`, whose `units` are given in that order. With
`default`, the rows of a `block` table without a `model` column carry an `M` too. Refuses an
`M` with a field the component already has, and a second default for `block`. A package
registering its models calls this from its `__init__`.
"""
function register_model!(block::Symbol, name::AbstractString, M::Type{<:AbstractModel},
                         units; default=false)
    clashes = intersect(fieldnames(M), fieldnames(ALL_BLOCKS[block]))
    isempty(clashes) ||
        throw(ArgumentError("$M shadows the $block fields $(join(clashes, ", "))"))
    length(units) == length(model_columns(M)) ||
        throw(ArgumentError("$M needs one unit per column"))
    default && get(DEFAULT_MODELS, block, name) != name && throw(ArgumentError(
        "$block already reads the default model $(DEFAULT_MODELS[block])"))
    MODELS[(block, name)] = (; type=M, units=collect(String, units))
    default && (DEFAULT_MODELS[block] = name)
    return M
end

"""Return the name of the model the rows of a `block` table without a `model` column read,
or `nothing`."""
default_model(block) = get(DEFAULT_MODELS, block, nothing)

"""
    row_model(field_value, block, name)

Return the model of a row of `block`: the one registered under `name`, under the block's
default where `name` is `missing` for a table without a `model` column, and `NoModel` where
that names no registered model. Each field of its type `M` is `field_value(M, field, unit)`.
"""
function row_model(field_value, block, name)
    model = get(MODELS, (block, coalesce(name, default_model(block))), nothing)
    isnothing(model) && return NoModel()
    M = model.type
    return M((field_value(M, field, unit)
              for (field, unit) in zip(model_columns(M), model.units))...)
end

"""Return `value` as `field` of model `M`, refusing `nothing` where the field cannot hold
it."""
function model_value(M, field, value)
    T = fieldtype(M, field)
    isnothing(value) && !(Nothing <: T) &&
        throw(ArgumentError("model $M needs its $field column filled"))
    return to_field(T, value)
end

"""
    model_type(block, name)

Return the model registered for `block` under `name`, or `NoModel` for `nothing` or an
unregistered name.
"""
function model_type(block, name)
    model = get(MODELS, (block, name), nothing)
    return isnothing(model) ? NoModel : model.type
end

"""
    model_registration(block, M)

Return the registration for `block` whose type `M` is a subtype of, such as a parametric
model's `UnionAll`: its name, that type and its column units. Return `nothing` for
`NoModel`.
"""
function model_registration(block, M)
    M === NoModel && return nothing
    for ((registered_block, name), model) in MODELS
        registered_block == block && M <: model.type &&
            return (; name, model.type, model.units)
    end
    throw(ArgumentError("$M is no model registered for $block"))
end

@inline function Base.getproperty(component::Component, name::Symbol)
    hasfield(typeof(component), name) && return getfield(component, name)
    return getproperty(getfield(component, :model), name)
end
@inline function Base.setproperty!(component::Component, name::Symbol, value)
    hasfield(typeof(component), name) || return setproperty!(component.model, name, value)
    return setfield!(component, name, to_field(fieldtype(typeof(component), name), value))
end
function Base.propertynames(component::Component)
    return (fieldnames(typeof(component))..., propertynames(component.model)...)
end

