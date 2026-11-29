### Changed

- BREAKING: `load_authoring` gives a winch the `gear_ratio` and `drum_radius` its row authors, and leaves them `nothing` where the row gives none, instead of copying the loading `Settings`' values into every winch. A tool fills an unset one from its own settings when it builds a run.
