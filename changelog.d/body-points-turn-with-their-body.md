### Fixed

- `place!` and `load_authoring` turn a point fixed in a body together with that body, also where no transform names the point. Before, a transform turning such points, as one turning a rigid wing's origin does, read them where they were authored, before the transform shifted its body: a kite authored away from its `base_pos` landed at a wrong elevation, the ram-air kite's at -67° for 60°. A second `place!` put it right.
