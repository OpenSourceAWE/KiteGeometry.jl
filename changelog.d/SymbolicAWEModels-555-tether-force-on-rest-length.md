### Changed

- A tether's `init_tether_force` sets its rest length by Hooke's law on the rest length, `stretched / (1 + force / unit_stiffness)`, the law SymbolicAWEModels' segments now follow; it used `stretched · (1 - force / unit_stiffness)`. A rest length moves by the square of the strain, 0.04 % at a 2 % stretch, and a force at or above the unit stiffness is no longer refused.
