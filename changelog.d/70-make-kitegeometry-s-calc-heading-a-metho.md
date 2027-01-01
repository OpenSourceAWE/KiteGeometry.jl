### Changed

- BREAKING: KiteGeometry no longer has a `calc_heading(R_b_to_w, pos)` of its own; use KiteUtils' `calc_heading(R_b_to_w, calc_elevation(pos), azimuth_east(pos); respos=false)`, which gives the same angle. `using KiteUtils, KiteGeometry` no longer leaves `calc_heading` ambiguous. Needs KiteUtils 0.15, whose heading turns the way a transform's does, so a transform places a kite as before.
