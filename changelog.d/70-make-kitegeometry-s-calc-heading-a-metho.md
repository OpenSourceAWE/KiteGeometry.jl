### Changed

- BREAKING: KiteGeometry no longer has a `calc_heading(R_b_to_w, pos)` of its own; use KiteUtils' `calc_heading(R_b_to_w, calc_elevation(pos), azimuth_east(pos); respos=false)`, which gives the same angle. `using KiteUtils, KiteGeometry` no longer leaves `calc_heading` ambiguous. Needs KiteUtils 0.15, whose heading turns the way a transform's does.
- A transform at or past the zenith gives its body the heading measured at the transform's own azimuth, so a kite turns smoothly through 90° elevation. Before, its heading jumped by the azimuth at exactly 90° and by half a turn beyond it. Below 90° a transform places a kite as before.
