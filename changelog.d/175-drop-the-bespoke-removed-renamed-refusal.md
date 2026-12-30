### Changed

- `load_authoring` refuses a segment's `type` column, a wing's or body's `mass` column and a tether's `init_unstretched_length` as it refuses any column nothing reads, naming the block and its columns, and `parse_dynamics_type("WING")` with `no dynamics type WING`, in place of the migration hints these inputs from SymbolicAWEModels' old format got.
