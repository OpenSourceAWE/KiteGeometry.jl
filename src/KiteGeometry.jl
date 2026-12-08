# SPDX-FileCopyrightText: 2026 Bart van de Lint
# SPDX-License-Identifier: MIT

"""
    KiteGeometry

One system definition for airborne wind energy systems: the topology, the geometry and the
material of a kite, a tether and a winch, in one type, `SystemDefinition`.

Its component types are generated from the awesIO structure schema by `src/build.jl`.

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

export SystemDefinition, Rows, Metadata, SystemMetadata, Material, SystemTether, Point, Segment, SpanwiseStation, Pulley,
       Tether, Winch, Wing, CanopyFace, Body, Tube, pos_KA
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

A reference to another component: its name, as a `Symbol`, or its index into its block
once a `SystemDefinition` has resolved it.
"""
const NameRef = Union{Int, Symbol}

"""
    Component

Supertype of the row types of the table blocks.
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
