### Changed

- BREAKING: a segment, a tube or a wing's canopy may carry its `Material` itself in place of a name, and `SystemDefinition` adds each one to `materials`, reusing a row of the same law and parameters and naming a new one `name_2`, `name_3`, … where its name is taken. `KiteGeometry.line_segment(name, points, set; …)` and `KiteGeometry.expand_tether!(points, segments, point_transforms, name, start_point, end_point, n, set; …)` no longer take a materials table: each segment they build carries its own material. `KiteGeometry.MaterialTable` is removed.
