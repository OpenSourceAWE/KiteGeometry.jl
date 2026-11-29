### Fixed

- `structure_document` writes a point's or body's position and a quaternion as a plain vector again, which the awesIO schema accepts; since v0.7.0 it wrote them as a `SizedVector` the schema refused.
