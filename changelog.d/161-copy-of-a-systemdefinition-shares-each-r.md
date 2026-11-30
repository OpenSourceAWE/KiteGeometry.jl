### Fixed

- BREAKING: `copy` of a `SystemDefinition` or of one of its rows gives each row a model of its own, so writing a model column through a copy's row no longer changes the original or another copy; `copy` of a model is new. A model type whose constructor does not take its fields in order needs its own `Base.copy` method.
