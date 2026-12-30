# Code structure of KiteGeometry.jl

KiteGeometry.jl is a small package. Its job is to hold an airborne-wind-energy system (the kite, tethers, winches and bridle) as one data type, `SystemDefinition`, and to read and write it in the **awesIO** structure format, as YAML or JSON.

## How the parts fit

```mermaid
flowchart TD
    schema["awesIO schema (YAML)"] -->|"build.jl"| types["_structure.jl<br/>generated types"]
    rows["rows.jl<br/>rows by name or index"] --> types
    models["models.jl<br/>extra columns per row"] --> types
    types --> system["SystemDefinition"]
    components["components.jl<br/>constructors, defaults"] --> system
    document["awesIO document<br/>(YAML, JSON)"] <-->|"document.jl"| system
    authoring["SymbolicAWEModels<br/>authoring YAML"] -->|"authoring.jl"| place["wings.jl: complete the wings<br/>placement.jl, transforms.jl:<br/>place the system"]
    place --> system
```

## Source files

The include order in [src/KiteGeometry.jl](../src/KiteGeometry.jl) matters, because each file builds on the ones before it.

| File | Role |
|---|---|
| [KiteGeometry.jl](../src/KiteGeometry.jl) | The module itself. It lists the exported and public names, and defines `NameRef` (a reference to another row, by name or by index) and the abstract type `Component`. |
| [rows.jl](../src/rows.jl) | `Rows`, the vector that holds a block's rows. It is indexed by position or by name, and refuses two rows with the same name. |
| [models.jl](../src/models.jl) | A plug-in registry that lets tools attach extra columns to a block's rows. Each component with a model is a `T{M}`, where `M <: AbstractModel` comes from the row's `model` column, or else from the block's default model (`NoModel` if none is registered). `register_model!` adds models. `getproperty` and `setproperty!` are overloaded so model fields read and write like ordinary fields. |
| [_structure.jl](../src/_structure.jl) | **Generated, do not edit.** It holds one struct per schema block (`Material`, `Point`, `Segment`, `SpanwiseStation`, `Pulley`, `Tether`, `Winch`, `Wing`, `CanopyFace`, `Body`, `Tube`), plus `Metadata`, `SystemDefinition` and the tables of blocks, units and defaults. Units are written into the docstrings. |
| [build.jl](../src/build.jl) | The generator for `_structure.jl`. It is a script, not part of the module. It reads the vendored schema [src/awesio/structure_schema.yml](../src/awesio/structure_schema.yml) and the pinned awesIO commit recorded in [gen/awesio.toml](../gen/awesio.toml). Run it with `julia --project src/build.jl`. |
| [components.jl](../src/components.jl) | Keyword constructors `T(; kwargs...)` for all components, with per-type `defaults` (for example `fixed=false` for a point). `to_field` converts document values (strings, nested vectors) into field types (names, static vectors and matrices). |
| [document.jl](../src/document.jl) | Converts between a `SystemDefinition` and a document. `SystemDefinition(dict; strict)` resolves name references to indices and checks the awesIO version. `structure_document` goes the other way. On top of these sit `load_structure`, `from_yaml`/`to_yaml` and `from_json`/`to_json`, plus `save_log` and `definition`, which store a definition with a KiteUtils log and read it back. `connectivity_sha` is a hash of the connectivity that catches state replayed against a structure with different indexing. Blocks the schema doesn't name are kept in `extras`. |
| [placement.jl](../src/placement.jl) | `place!` puts a definition where its transforms say. It moves rigid bodies with their attached points, and sets segment rest lengths and the initial stretch of tethers and pulleys. The file also contains the wing-frame fit and the quaternion and rotation helpers. |
| [transforms.jl](../src/transforms.jl) | `Transform`, the elevation, azimuth and heading that place a group of points and bodies, and `Pose`, the positions and rotations it acts on. `place_transforms!` applies the transforms, `reposition!` moves a placed system to new angles, and `transform_velocities` gives the matching velocities. |
| [wings.jl](../src/wings.jl) | `complete_wings!` works out what a wing's row leaves open, such as its frame, mass and inertia. A tool describes its own wing models to it by adding a `wing_spec` method. |
| [authoring.jl](../src/authoring.jl) | `load_authoring` reads SymbolicAWEModels' **authoring** YAML dialect: points given as `pos_cad`, tethers given by segment count and length, `variables` and multi-variables, and `transforms`. It fills in a missing tether material from KiteUtils `Settings`, completes the wings and places the system, and returns the definition together with its transforms. It refuses cells that nothing reads. |

## Tests and data

- [test/runtests.jl](../test/runtests.jl) automatically includes every `test-*.jl` file as its own testset:
  - [test-structure.jl](../test/test-structure.jl) covers reading and writing awesIO documents, models and `Rows`.
  - [test-authoring.jl](../test/test-authoring.jl) covers `load_authoring` and completing wings.
  - [test-placement.jl](../test/test-placement.jl) covers `place!`, tether lengths and the rotation helpers.
  - [test-transforms.jl](../test/test-transforms.jl) covers chained transforms, `reposition!` and velocities.
  - [test-log.jl](../test/test-log.jl) covers saving a definition with a log.
- [test/helpers.jl](../test/helpers.jl) holds what these files share; it is not a testset.
- `test/data/` holds the fixtures:
  - awesIO documents vendored from awesIO: `v3_beam_structure.yml` and `v3_psm_structure.yml`;
  - authoring-format inputs: the `2plate_kite/`, `v3_psm/` and `sam_cases/` folders, `chained_transforms.yaml` and `weighted_ref.yaml`;
  - reference values the results are compared with: `2plate_kite_structure.yml` and `sam_placed.yml`.

## Everything else

- `docs/` is a Documenter site; [docs/src/structure.md](src/structure.md) is the API page.
- `bin/` holds helper scripts for installing, starting Julia, releasing, REUSE licence linting and updating the default manifests.
- The rest comes from a copier template: the CI workflows in `.github/`, the REUSE licence headers, and the `Manifest-v1.1x.toml.default` files.

## Design principle

The awesIO schema is the single source of truth: the component types are generated from it, so a schema change means updating `gen/awesio.toml` and the vendored schema, then re-running `build.jl`.
