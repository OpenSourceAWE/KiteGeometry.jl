### Changed

- A reference that names no row is refused with the block, row and column it sits in, `ArgumentError("tethers row main, column start_point: no points named ground")` where it read `"no points named ground"`; a tool model's reference columns name their own column. Still an `ArgumentError`.
