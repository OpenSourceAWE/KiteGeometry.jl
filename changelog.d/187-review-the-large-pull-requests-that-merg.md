### Fixed

- `place!` and `load_authoring` put a transform's `base_point` at its `base_pos` also where the transform does not move that point, such as a ground anchor naming no transform. Since v0.7.0 the point stayed behind and the members were turned about where it stood, so a `base_pos` other than the authored position misplaced them, further with each placing.
- Transforms sharing a base point are each placed about it. Before, every one after the first left its members where they were authored.
- A chained transform no longer moves its members twice by a tether's `init_stretched_length`: a kite chained to its control unit lands at its authored distance from it. Before, it landed further away by the length the tether was stretched.
- `KiteGeometry.particle_wing_parts` counts the bodies of a tube the wing's points ride, as it does a body they ride, so `wing_mass_shares` no longer adds the kite's mass to a wing whose tubes' bodies carry it.
