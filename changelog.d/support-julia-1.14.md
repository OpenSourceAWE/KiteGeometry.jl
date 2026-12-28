### Added

- Support Julia 1.14, also the optimized build, the juliaup channel `1.14+opt`: `Manifest-v1.14.toml.default` is its default manifest, and CI tests it on Ubuntu, with its release candidate until 1.14.0 is out.

### Changed

- `bin/update_default_manifests` uses the channel `<version>+opt` of a Julia version if only that one is installed.
