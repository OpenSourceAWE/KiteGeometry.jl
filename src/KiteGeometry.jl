# SPDX-FileCopyrightText: 2026 Bart van de Lint
# SPDX-License-Identifier: MIT

"""
    KiteGeometry

KiteGeometry describes an airborne wind energy system in one type, `SystemDefinition`: which
points, lines, tubes, wings and winches it has, how they connect, where they are and what
they are made of.

`src/build.jl` generates its component types from the awesIO schemas.

See the [documentation](https://OpenSourceAWE.github.io/KiteGeometry.jl/stable/)
for more information.
"""
module KiteGeometry

using JSON: JSON
using KiteUtils: KiteUtils, Logger, Settings, SysLog, save_log, wrap2pi
using LinearAlgebra: Diagonal, I, cross, dot, norm, normalize
using OrderedCollections: OrderedDict, OrderedSet
using SHA: sha256
using StaticArrays: MMatrix, MVector, SMatrix, StaticMatrix, SVector
using YAML: YAML

export SystemDefinition, Rows, Metadata, SystemMetadata, Material, SystemTether, Point,
       Segment, SpanwiseStation, Pulley, Tether, Winch, Wing, CanopyFace, Body, Tube, pos_KA
export Transform, Pose, place!, place_transforms!, reposition!,
       transform_velocities, calc_heading
export NameRef, AbstractModel, NoModel, register_model!, model_type, model_columns,
       model_references, WeightedRefs, WingSpec, wing_spec
export load_structure, load_authoring, complete_wings!, wing_mass_shares,
       structure_document, system_document, save_structures, document_cell,
       connectivity_sha, system_sha
export from_yaml, to_yaml, from_json, to_json
public definition, unit_stiffness, resolve_material, expand_tether!, line_segment,
       row_index
public Component, parse_table, tube_law_parameters
public ref_position, WingFrame, wing_frame, connected_body_groups, tether_ends,
       particle_wing_parts
public quaternion_to_rotation_matrix, rotation_matrix_to_quaternion, rotate_v_around_k,
       calc_R_t_to_w, turn_rotation, turn!, segment_length,
       parse_dynamics_type, Positions

"""
    NameRef

Refers to another component by its name, a `Symbol`, or by its index into its block once a
`SystemDefinition` has resolved it.
"""
const NameRef = Union{Int, Symbol}

"""
    Component

`Component` is the supertype of the row types of the table blocks.
"""
abstract type Component end

include("rows.jl")
include("models.jl")
include("_structure.jl")
include("components.jl")
include("yaml_writer.jl")
include("document.jl")
include("placement.jl")
include("transforms.jl")
include("wings.jl")
include("authoring.jl")

end
