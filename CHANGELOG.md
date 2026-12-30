<!--
SPDX-FileCopyrightText: 2026 Bart van de Lint
SPDX-License-Identifier: MIT
-->

# Changelog

<!-- A change is recorded in changelog.d/, one file per pull request; a release folds them into a dated section here. -->

## KiteGeometry v0.8.5 2026-12-30

### Changed

- `load_authoring` refuses a segment's `type` column, a wing's or body's `mass` column and a tether's `init_unstretched_length` as it refuses any column nothing reads, naming the block and its columns, and `parse_dynamics_type("WING")` with `no dynamics type WING`, in place of the migration hints these inputs from SymbolicAWEModels' old format got.
- `bin/update_default_manifests` uses the channel `<version>+opt` of a Julia version if only that one is installed.

### Fixed

- `place!` and `load_authoring` turn a point fixed in a body together with that body, also where no transform names the point. Before, a transform turning such points, as one turning a rigid wing's origin does, read them where they were authored, before the transform shifted its body: a kite authored away from its `base_pos` landed at a wrong elevation, the ram-air kite's at -67° for 60°. A second `place!` put it right.

### Added

- Support Julia 1.14, also the optimized build, the juliaup channel `1.14+opt`: `Manifest-v1.14.toml.default` is its default manifest, and CI tests it on Ubuntu, with its release candidate until 1.14.0 is out.

## KiteGeometry v0.8.4 2026-12-28

### Changed

- Allow KiteUtils 0.15 next to 0.13 and 0.14. The heading of a transform keeps its sign: KiteGeometry computes it itself and does not use the heading of KiteUtils.

## KiteGeometry v0.8.3 2026-12-22

### Changed

- A tether's `init_tether_force` sets its rest length by Hooke's law on the rest length, `stretched / (1 + force / unit_stiffness)`, the law SymbolicAWEModels' segments now follow; it used `stretched · (1 - force / unit_stiffness)`. A rest length moves by the square of the strain, 0.04 % at a 2 % stretch, and a force at or above the unit stiffness is no longer refused.

## KiteGeometry v0.8.2 2026-12-17

### Fixed

- `place!` and `load_authoring` put a transform's `base_point` at its `base_pos` also where the transform does not move that point, such as a ground anchor naming no transform. Before, the point stayed where it was authored, and since v0.7.0 the members were turned about it there: a `base_pos` other than the authored position misplaced them, further with each placing. A base point fixed in a body that no transform moves takes that body with it.
- Transforms sharing a base point are each placed about it. Before, once one of them moved that point, the next left its members where they were authored.
- A chained transform no longer moves its members twice by a tether's `init_stretched_length`: a kite chained to its control unit lands at its authored distance from it. Before, it landed off by the length the tether was stretched. A tool calling `place_transforms!` itself passes as its second pose a copy of the first with the tethers already stretched, not the authored one: the members are placed from it.
- `KiteGeometry.particle_wing_parts` counts the bodies of a tube the wing's points ride, as it does a body they ride, so `wing_mass_shares` no longer adds the kite's mass to a wing whose tubes' bodies carry it.
- `complete_wings!` no longer warns that a particle wing with no body has zero mass, since it completes nothing there; `wing_mass_shares` still does.

## KiteGeometry v0.8.1 2026-12-09

### Changed

- `document_cell` writes a `Tuple` as a list, as it does a vector.
- A point riding a wing that does not exist is refused with `no bodies named <wing>` (or `no bodies at index <n>`), as any other missing body is, instead of `no wings <wing>`.

### Added

- `wing_spec(model, set)`: `complete_wings!` asks a wing's model for its `WingSpec` with the kite's settings, so a tool can weigh a wing from what the settings name, such as the inertia of its `.obj` mesh. By default it is `wing_spec(model)`.

## KiteGeometry v0.8.0 2026-12-07

### Changed

- BREAKING: a segment, a tube or a wing's canopy may carry its `Material` itself in place of a name, and `SystemDefinition` adds each one to `materials`, reusing a row of the same law and parameters and naming a new one `name_2`, `name_3`, … where its name is taken. `KiteGeometry.line_segment(name, points, set; …)` and `KiteGeometry.expand_tether!(points, segments, point_transforms, name, start_point, end_point, n, set; …)` no longer take a materials table: each segment they build carries its own material. `KiteGeometry.MaterialTable` is removed.

## KiteGeometry v0.7.2 2026-11-30

### Fixed

- `copy` of a `SystemDefinition` or of one of its rows gives each row a model of its own, so writing a model column through a copy's row no longer changes the original or another copy; `copy` of a model is new. A model type whose constructor does not take its fields in order needs its own `Base.copy` method.

### Changed

- A reference that names no row is refused with the block, row and column it sits in, `ArgumentError("tethers row main, column start_point: no points named ground")` where it read `"no points named ground"`; a tool model's reference columns name their own column. Still an `ArgumentError`.

## KiteGeometry v0.7.1 2026-11-30

### Fixed

- `structure_document` writes a point's or body's position and a quaternion as a plain vector again, which the awesIO schema accepts; since v0.7.0 it wrote them as a `SizedVector` the schema refused.

### Added

- `copy` of a `SystemDefinition`, of one of its rows or its `Metadata`, and of a `Transform`: a new one whose rows and arrays are its own and whose models are shared, so placing the copy leaves the original alone.

## KiteGeometry v0.7.0 2026-11-29

### Added

- Public, for a tool that turns its own state with a pose: `KiteGeometry.turn_rotation(pose, transforms, transform)`, the rotation `reposition!` and `place_transforms!` give one transform's members, and `KiteGeometry.turn!(pose, transforms, transform)`, which turns them by it and returns it; `KiteGeometry.calc_R_t_to_w` and `KiteGeometry.rotate_v_around_k`.
- `KiteGeometry.MaterialTable()` is an empty table with no variables, for a structure built in Julia.
- `document_cell(value)`: a tool whose model column holds a value of its own type adds a method for that type, returning the table, vector, string or number `to_yaml`, `to_json` and `structure_document` write for it. The model's constructor reads the cell back, as before.
- `wing_mass_shares(system, wing, mass)` gives the mass each point of a wing takes of a wing mass, as a `Dict` of point index to kg, without changing the definition.

### Changed

- `KiteGeometry.calc_R_t_to_w` takes symbolic numbers, such as ModelingToolkit's, as well as plain ones, and gives the same result as before for plain ones.
- BREAKING: `load_authoring` gives a winch the `gear_ratio` and `drum_radius` its row authors, and leaves them `nothing` where the row gives none, instead of copying the loading `Settings`' values into every winch. A tool fills an unset one from its own settings when it builds a run.
- BREAKING: `complete_wings!`, and so `load_authoring`, no longer write the kite's mass `set.mass` into a wing's point rows: points keep the `extra_mass` they were authored with. Wing bodies are posed and given inertia as before, as if those points carried their shares. A tool that read the filled masses off the rows applies `wing_mass_shares` with its own mass instead.

## KiteGeometry v0.6.3 2026-11-25

### Added

- `KiteGeometry.particle_wing_parts(system, wing)` is public: the points and bodies that carry a particle wing's mass.

### Fixed

- A particle wing's mass counts the bodies tube-connected to a body its stations' models name (`model_references` targeting `:bodies`), not only to the bodies its points ride. `complete_wings!` no longer gives such a wing the kite's mass where those bodies carry some.

## KiteGeometry v0.6.2 2026-11-25

### Added

- Public, for a tool that builds on a definition: `KiteGeometry.quaternion_to_rotation_matrix` and `KiteGeometry.rotation_matrix_to_quaternion`, `KiteGeometry.segment_length`, `KiteGeometry.parse_dynamics_type` and `KiteGeometry.Positions`. Both rotation conversions take symbolic numbers, such as ModelingToolkit's, as well as plain ones, and give the same result as before for plain ones.

### Fixed

- `to_yaml`, `to_json` and `structure_document` refuse a cell that YAML and JSON cannot write back, such as a material whose `unit_stiffness` is a Julia function, with an `ArgumentError` naming the block, the row and the column. Before, YAML wrote it as a comment and JSON as a string, and the material read back without it.

## KiteGeometry v0.6.1 2026-11-25

### Fixed

- `complete_wings!` takes a wing's mesh centre and its unit inertia each where its model gives it, and the other from the wing's frame points. Before, a wing that gave only one of the two lost it: one with a unit inertia but no centre, and massless frame points, got no inertia.
- An empty list of reference points, such as a wing's `origin=[]`, is refused with an `ArgumentError` naming it, rather than a `BoundsError`.

## KiteGeometry v0.6.0 2026-11-24

### Added

- Public, for a tool that models a definition: `KiteGeometry.Component`, the supertype of every row type; `KiteGeometry.WingFrame`, `KiteGeometry.wing_frame` and `KiteGeometry.ref_position`, a wing frame from its reference points; `KiteGeometry.connected_body_groups`, the bodies tubes join; `KiteGeometry.tube_law_parameters`, the parameters a tube's material takes from its law; and `KiteGeometry.parse_table`, the rows of a table in the authoring YAML's format.
- `complete_wings!(system, set)` gives a definition's wings their mass and puts each wing's body in its design pose, as `load_authoring` does, so a definition built in Julia completes to the same wing. What frames and weighs a wing is the `WingSpec` its model gives through a `wing_spec(model)` method: whether it is a particle wing, its frame reference points, and its mesh centre and inertia. A wing whose model adds no such method is left as it is. A wing's frame points are the points of its stations and those fixed in its body; a wing with none keeps its body's pose and gets the inertia its unit inertia gives its body's mass.
- `model_references(M)` declares the columns of a model that refer to rows, with `WeightedRefs` for reference points: a document gives them by name and a definition holds them as indices.
- A `Tether` built in Julia may leave its `start_point` and `end_point` unset, `Tether(; name, segments)`: a `SystemDefinition` sets them to its first segment's first point and its last segment's second point, which the public `KiteGeometry.tether_ends(system, tether)` gives.

### Fixed

- Reading or writing a row's property, a field of the row or of its model, is inlined at the call site, so a constant name compiles to a field access.

### Changed

- BREAKING: `load_authoring` no longer reads a wing's `dynamics_type` or deprecated `type`, `origin_idx`, `z_ref_points`, `y_ref_points`, `com` and `unit_inertia` itself, but completes its wings with `complete_wings!`. These columns must be fields of the wing's registered model, or they are refused as unread, and the wing is completed only where that model gives a `WingSpec`.
- BREAKING: A component built by its keyword constructor, such as `Point(; name, pos_ENU)`, carries its block's registered default model where every column of that model can be unset, as a loaded row without a `model` column does, rather than `NoModel()`; a `model` passed explicitly still wins.

## KiteGeometry v0.5.0 2026-11-13

### Added

- `place!(system, transforms; ignore_l0)` places any definition from where it stands, working on its own rows: tether lengths, rest lengths, pulleys, transforms, body points and wing frames, whether it was loaded, built in Julia, or a transform changed. `KiteGeometry.line_segment` is public, making one segment as the loader does for a definition built in Julia.
- Columns from awesIO: a tether's `init_stretched_length`, `init_tether_force` and `init_stretch_frac`, which `place!` places it by; a body's `fixed`, true for a body held in the world; a point's `tube`, the tube it rides between its two bodies; and a wing's `body`, the body its KA frame moves with. `load_authoring` fills them from the authoring YAML.
- `Rows` holds any elements named by a `Symbol`, not only a block's rows, a name lookup takes constant time without scanning, and `KiteGeometry.row_index(rows, name)` gives the position of a name.

### Changed

- BREAKING: A row's `name` and a `Transform`'s `name` are constant: `point.name = :x` errors, and a row is renamed by replacing it, `system.points[2] = Point(; name="x", ...)`. `Rows` refuses an element whose name is not a `Symbol` or can change in place.
- BREAKING: `Rows` refuses the write that would give two rows one name, rather than a later lookup of that name, so a reordering in place such as `reverse!(rows)` is refused; `Rows(reverse(rows))` builds the reordered rows. `Rows(vector)` holds a copy of `vector`, and `resize!` of rows is gone: rows are added by `push!`, `insert!` or `append!`.
- BREAKING: `load_authoring` no longer takes `place`; it always returns the placed definition.
- BREAKING: `place!(system, transforms)` is the whole placement rather than the transforms alone. A tether with no `init_*` column keeps its rest lengths instead of having them shared equally over its placed length, a tether's rest length is shared over its segments in proportion to their rest lengths rather than equally, and a body transform with no `rot_point` turns the body's centre of mass rather than its origin.
- BREAKING: `Pose(system)` reads and writes the definition's rows rather than copying them; `copy` it for a snapshot.
- BREAKING: `expand_tether!` takes a tether's `init_*` columns as the keyword `init` instead of a positional argument.
- BREAKING: a point's `tube` column is read by the loader and is no model's field, so a tool's registered model must drop it. A `BODY_STATIC` point naming a `tube` rides both of its bodies rather than the body of the wing it names, and naming a `tube` and a `body` is refused.
- An optional column with a default in the schema, as a body's `fixed`, holds that default rather than `nothing` where a document leaves it out, and is written only where a row differs from it. `Metadata` is mutable and compares by its fields.

## KiteGeometry v0.4.0 2026-11-07

### Added

- `KiteGeometry.unit_stiffness(material, diameter)` and `KiteGeometry.unit_stiffness(segment, materials)` give the axial stiffness times rest length [N] of a `linear` material at a diameter, or of a segment from its material, `nothing` for another law, without allocating for a `Float64` modulus; and `KiteGeometry.resolve_material` is public.
- `KiteGeometry.expand_tether!` and `KiteGeometry.MaterialTable` are public, and a tether's stiffness may be a callable force law, which becomes a material of law `unit_stiffness` holding it.

### Changed

- BREAKING: KiteGeometry no longer defines `SegmentSpring` or registers the segment model `spring`. A segment row, and the segments a tether row expands to, carry the segment model a tool registers, its columns as the YAML authors them, so a document holds `damping_per_stiffness` where the YAML gives it rather than a `unit_damping` worked out from it, and no compression column a row leaves unset. Without such a model a segment is `Segment{NoModel}` and a YAML giving damping or compression columns is refused. `resolve_material` returns `(diameter, stiffness, density)`, and `expand_tether!` takes the model of its segments as `segment_model`.
- BREAKING: A transform's `azimuth` and `azimuth_vel` turn anti-clockwise, from east towards north, as `atan(y, x)` and KiteUtils 0.14's `azimuth_east` do, so a YAML with a non-zero azimuth now places mirrored about the east axis: 30° puts the object north of east rather than south. Heading keeps its sense.
- Works with KiteUtils 0.14 as well as 0.13.1.

## KiteGeometry v0.3.3 2026-10-28

### Fixed

- A row whose model is an instance of a registered parametric model type, such as `BodyModel{AeroVSM, RigidDynamics}` registered as `BodyModel`, is written under that model's name rather than refused as unregistered.
- Two rows of a block with one name are refused wherever a definition gets them, with `ArgumentError: two tethers are named main_tether`: two authored tethers no longer report the points generated from their name, and looking up or writing a definition whose rows were renamed or pushed into a clash refuses it rather than taking the first row or writing a document that cannot be read back.

## KiteGeometry v0.3.2 2026-10-21

### Added

- A block's rows are `Rows`, found by their name as well as their position: `system.points[:kite]` and `system.points["kite"]`. `load_authoring` returns its transforms as `Rows` too.
- `load_authoring(authored::AbstractDict; set, name)` loads a parsed authoring document, so a tool can build one in code rather than write a file.
- `load_authoring(...; place=false)` leaves the definition in its design pose, for a tool that places it itself.

### Changed

- A row's `name`, a `Transform`'s `name` and a reference by name (`NameRef`) are `Symbol`s, not `String`s: `system.points[1].name == :kite`. Documents and keyword constructors still take names as strings, and writing a document writes them as strings.

## KiteGeometry v0.3.1 2026-10-19

### Added

- `Metadata(; name, n_points)` builds metadata by keyword, with the other fields defaulting to an empty description and note, the awesIO version this package reads, the structure schema, and an empty `connectivity_sha`.

## KiteGeometry v0.3.0 2026-10-18

### Added

- `Transform`, kept beside a `SystemDefinition`: the points and bodies it moves, its base, and its elevation, azimuth and heading with their rates. A transform can be chained on another. `place!(system, transforms)` applies changed transforms to a definition, and `reposition!` and `transform_velocities` act on a `Pose`, the positions and body frames of a run.
- Rows are mutable: `point.extra_mass = 2.5` and `point.pos_ENU .= [1, 2, 3]` change a row in place, and a field of its model is set through the row (`tube.EA = 3e5`). Vector and matrix fields are `MVector`/`MMatrix` rather than `SVector`/`SMatrix`, so reading one gives the row's own array and not a copy. Rows and models compare and hash by their fields.
- `model_columns(M)` names the fields of a model type that are document columns, all of them unless a method says fewer; a model may keep fields of its own that are neither read nor written.
- `load_authoring` keeps every block it does not read, such as a plate wing's `surfaces`, as an extra block instead of refusing it. A wing's `dynamics_type`, `origin_idx`, `z_ref_points` and `y_ref_points` reach a registered wing model that has fields of those names.

### Changed

- BREAKING: `load_authoring` refuses with `error(...)` (an `ErrorException`) naming the offending row instead of an `ArgumentError`, refuses a station's point that names no wing or another wing, and names the point whose wing does not exist.
- BREAKING: `load_authoring` returns the definition and its transforms, and places the system by its transforms' elevation, azimuth and heading, as SymbolicAWEModels does, rather than at zenith. It reads chained transforms (`base_transform_idx`), and the transforms are no longer kept as an extra block of the definition.

### Fixed

- `load_authoring` reads `0` in an optional reference column (`wing_idx`, `transform_idx`, `body_idx`) as none, as SymbolicAWEModels writes it.
- A model field typed `Any` no longer overflows the stack when it is filled.
- `load_authoring` reads an authoring YAML in file order, so a cyclic variable reference is reported from its first variable in the file on every Julia version.
- The points `load_authoring` adds along a tether and the body it adds for each wing carry their block's default model, where that model needs no column filled, so the definition reads back from its own YAML with the same models.

## KiteGeometry v0.2.0 2026-10-16

### Added

- The `materials` block and its `Material` rows; segments, tubes and a wing's `canopy_material` name one.
- A wing's `pos_ENU` and `Q_KA2ENU`, the origin and rotation of its KA frame, and `pos_KA(wing, pos_ENU)`, which puts a world position into that frame.
- Optional awesIO columns are fields that are `nothing` where a document leaves them out, and are written only where a row fills them.

### Changed

- BREAKING: KiteGeometry follows awesIO 0.1.0 (1-Bart-1/awesIO@99a36e2) and refuses awesIO 1.0.0 documents. A point is `name`, `fixed`, `body`, `pos_ENU`; a segment `name`, `points`; `l0` is the optional `rest_length`, `Station` is `SpanwiseStation` in the `spanwise_stations` block, and a body's `Q_KA_to_ENU` is `Q_KA2ENU`. `DynamicsType`, point drag, a segment's density and `unit_stiffness`, a body's and a station's type, and a pulley's type and efficiency are no longer fields; the last four are columns of the models a tool registers.
- BREAKING: `load_authoring` writes the kite at zenith: transforms only shift their members so the base point is at its base position, each wing's KA frame is the authoring frame so shifted, and the `transforms` block is kept as an extra block. Segment stiffness and density become `linear` materials, and a tube's `breukels2011` law a material with SymbolicAWEModels' constants.
- The writer leaves out the `model` column of a table whose rows all read their block's default model, and a model column no row fills. A model column a document leaves out reads as unset where its field can be `nothing`.

### Fixed

- A model field typed `Union{Nothing, Float64, Vector{Float64}}` reads a cell holding one number or a vector; both were refused with a `MethodError`.

## KiteGeometry v0.1.1 2026-10-15

### Added

- `save_log(logger, system, name)` saves a KiteUtils log with the `SystemDefinition` `system` in its metadata under `topology`, and `KiteGeometry.definition(log)` reads it back from a log `load_log` loaded.

## KiteGeometry v0.1.0 2026-10-09

### Added

- `SystemDefinition` and its components `Point`, `Segment`, `Station`, `Pulley`,
  `Tether`, `Winch`, `Wing`, `CanopyFace`, `Body` and `Tube`, generated from the
  awesIO structure schema 1.0.0; `load_structure` reads a structure document and
  `structure_document` writes one back, units and extra blocks included.
- `to_yaml`/`from_yaml` and `to_json`/`from_json` write and read a structure
  document as text, and `KiteGeometry.definition` reads the `topology` string a
  log carries. Reading refuses a document whose `connectivity_sha` does not
  describe its own tables or whose `awesIO_version` is another major version,
  and warns on another minor version.
- `connectivity_sha` hashes the schema's connectivity preimage;
  `structure_document` writes the system's own.
- Every component `T{M}` carries a `model::M` whose fields it forwards;
  `register_model!(block, name, M, units; default)` maps a row's `model` column
  to `M`, built from its extra columns in the units it was registered with, and
  with `default=true` makes `M` the model of rows without a `model` column.
  Reading refuses any other filled extra column, or with `strict=false` drops it
  with a warning.
- `SegmentSpring`, the segment model `spring`: a segment's `unit_damping`,
  `compression_frac` and `compression_damping_frac`.
- `load_authoring(path; set)` reads the authoring YAML, `canopy_faces` included,
  with `set`'s KiteUtils settings for what a row leaves out, and returns the
  placed `SystemDefinition`: tethers at their stretched lengths and `transforms`
  applied. It refuses a filled cell or block nothing reads.
- Julia 1.12 and 1.13 are supported.
