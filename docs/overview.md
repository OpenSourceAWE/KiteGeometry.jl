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

The include order in [src/KiteGeometry.jl](../src/KiteGeometry.jl) matters only for what a file needs while it loads, such as a type named in a struct or a method signature. Function bodies also call functions from files included later. The [API page](src/structure.md) describes the behaviour in detail.

| File | Role |
|---|---|
| [KiteGeometry.jl](../src/KiteGeometry.jl) | The module itself. It lists the exported and public names, and defines `NameRef` (a reference to another row, by name or by index) and the abstract type `Component`. |
| [rows.jl](../src/rows.jl) | `Rows`, the vector that holds a block's rows. It is indexed by position or by name, and refuses two rows with the same name. |
| [models.jl](../src/models.jl) | The registry through which a tool attaches [models](src/structure.md#models), its own extra columns, to a block's rows. |
| [_structure.jl](../src/_structure.jl) | **Generated, do not edit.** It holds one struct per schema block (`Material`, `Point`, `Segment`, `SpanwiseStation`, `Pulley`, `Tether`, `Winch`, `Wing`, `CanopyFace`, `Body`, `Tube`), plus `Metadata`, `SystemDefinition` and the tables of blocks, units and defaults. Units are written into the docstrings. |
| [build.jl](../src/build.jl) | The generator for `_structure.jl`. It is a script, not part of the module. It reads the vendored schema [src/awesio/structure_schema.yml](../src/awesio/structure_schema.yml) and the pinned awesIO commit recorded in [gen/awesio.toml](../gen/awesio.toml). Run it with `julia --project src/build.jl`. |
| [components.jl](../src/components.jl) | What all row types share: keyword constructors with their defaults, conversion of document values into field types, copying, equality and hashing. It also defines `pos_KA`. |
| [document.jl](../src/document.jl) | Reads and writes a `SystemDefinition` as an awesIO document, in [YAML or JSON](src/structure.md#yaml-and-json) or inside a [KiteUtils log](src/structure.md#logs), and resolves the names rows refer to each other by. |
| [placement.jl](../src/placement.jl) | [`place!`](src/structure.md#placing), which puts a definition where its transforms and tethers say, with the wing-frame and rotation helpers it needs. |
| [transforms.jl](../src/transforms.jl) | [`Transform` and `Pose`](src/structure.md#transforms), and the functions that turn a system to an elevation, azimuth and heading. |
| [wings.jl](../src/wings.jl) | [`complete_wings!`](src/structure.md#placing), which gives each wing's body its pose and inertia. It does not add mass to a wing that carries none of its own: the tool applies the shares from `wing_mass_shares` itself. |
| [authoring.jl](../src/authoring.jl) | [`load_authoring`](src/structure.md#symbolicawemodels-authoring-yaml), which reads SymbolicAWEModels' authoring YAML into a placed `SystemDefinition` and its transforms. |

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

- `docs/src/` holds the pages of the Documenter site; [structure.md](src/structure.md) is the API page. This overview is not part of the site: the README links to it.
- `bin/` holds helper scripts for installing, starting Julia, releasing, REUSE licence linting and updating the tracked `Manifest-v*.toml.default` files.
- `.github/` holds the CI workflows. The package started from the BestieTemplate copier template, whose answers are in `.copier-answers.yml`.

## Design principle

The awesIO schema is the single source of truth: the component types are generated from it. A schema change takes these steps:

1. Update `gen/awesio.toml`, the vendored schema and the two vendored example documents to the same awesIO commit.
2. If the schema has a new kind of column, add its Julia type to `COLUMN_TYPES` in `src/build.jl`.
3. Re-run `src/build.jl`.
4. If a new column refers to other rows, add it to `REFERENCES` in `src/document.jl`, so that its names are resolved.
