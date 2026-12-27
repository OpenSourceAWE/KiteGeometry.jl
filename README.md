# KiteGeometry

[![Stable Documentation](https://img.shields.io/badge/docs-stable-blue.svg)](https://OpenSourceAWE.github.io/KiteGeometry.jl/stable)
[![Development documentation](https://img.shields.io/badge/docs-dev-blue.svg)](https://OpenSourceAWE.github.io/KiteGeometry.jl/dev)
[![Test workflow status](https://github.com/OpenSourceAWE/KiteGeometry.jl/actions/workflows/Test.yml/badge.svg?branch=main)](https://github.com/OpenSourceAWE/KiteGeometry.jl/actions/workflows/Test.yml?query=branch%3Amain)
[![Coverage](https://codecov.io/gh/OpenSourceAWE/KiteGeometry.jl/branch/main/graph/badge.svg)](https://codecov.io/gh/OpenSourceAWE/KiteGeometry.jl)
[![Docs workflow Status](https://github.com/OpenSourceAWE/KiteGeometry.jl/actions/workflows/Docs.yml/badge.svg?branch=main)](https://github.com/OpenSourceAWE/KiteGeometry.jl/actions/workflows/Docs.yml?query=branch%3Amain)
[![BestieTemplate](https://img.shields.io/endpoint?url=https://raw.githubusercontent.com/JuliaBesties/BestieTemplate.jl/main/docs/src/assets/badge.json)](https://github.com/JuliaBesties/BestieTemplate.jl)

KiteGeometry describes an airborne wind energy system in one Julia type, `SystemDefinition`: its kite, bridle, tethers and winches, how they connect, where they are and what they are made of. A simulator, an aerodynamic model or a plotting tool can then read the same system instead of each asking you to describe it again.

## What it is good for

- **You describe a system once.** You build it from named rows such as `Point`, `Segment`, `Tether`, `Winch` and `Wing` in Julia, or load it from a YAML file.
- **You put it where you want it.** `place!` stretches the tethers to the lengths you ask for and turns the kite to the elevation, azimuth and heading you give.
- **You exchange it with other tools.** KiteGeometry reads and writes the [awesIO](https://github.com/awegroup/awesIO) format as YAML and JSON. By default, loading a structure refuses a reference to a row that does not exist and a filled table column it does not know, and says which one.
- **You keep it with your results.** `save_log` stores the definition inside a [KiteUtils](https://github.com/OpenSourceAWE/KiteUtils.jl) log, so the log still says which system it belongs to.
- **You extend it for your own tool.** A package registers a model to add its own columns to a row, such as a damping or a drag coefficient.

KiteGeometry does not simulate anything. [SymbolicAWEModels](https://github.com/OpenSourceAWE/SymbolicAWEModels.jl) does, and it builds its models from a `SystemDefinition`.

## Example

You install the package with `using Pkg; Pkg.add("KiteGeometry")`. This example hangs a kite on a 100 m line, turns it to an elevation of 60°, and saves and reloads it:

```julia
using KiteGeometry

dyneema = Material(; name=:dyneema, law="linear",
                   parameters=Dict("density" => 724.0, "youngs_modulus" => 5.5e10))
points = [Point(; name=:ground, fixed=true, pos_ENU=[0.0, 0.0, 0.0]),
          Point(; name=:kite, pos_ENU=[0.0, 0.0, 100.0], extra_mass=6.0)]
line = Segment(; name=:line, points=(:ground, :kite), diameter=0.004, material=dyneema)
system = SystemDefinition(; metadata=Metadata(; name="my_kite", n_points=2),
                          points, segments=[line])

to_60_degrees = Transform(; name=:launch, elevation=deg2rad(60), azimuth=0.0, heading=0.0,
                          base_point=1, base_pos=[0.0, 0.0, 0.0],
                          rot_point=[2 => 1.0], points=[1, 2])
place!(system, [to_60_degrees])
system.points[:kite].pos_ENU    # [50.0, 0.0, 86.6]

save_structures("system.yml", "my_kite.yml" => system; name="my_kite")
load_structure("my_kite.yml")
```

The [documentation](https://OpenSourceAWE.github.io/KiteGeometry.jl/stable) describes every row, function and file format.

## License

KiteGeometry is released under the [MIT license](LICENSE).
