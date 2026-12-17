# SPDX-FileCopyrightText: 2025 Bart van de Lint
# SPDX-License-Identifier: MIT

"""
    Transform

The rigid motion that takes some of a system's points and bodies from the frame they are
authored in to their pose in the world. It turns its object, the weighted `rot_point`
else the position of `body`, to `elevation` and `azimuth` seen from its base, and about
that radial until the frame of `body` has `heading`. The base is `base_pos`, where
`base_point` is moved to, or the object `base_transform` turns. References are indices
into the system's blocks and into the transforms.
"""
mutable struct Transform
    "unique name of the transform"
    const name::Symbol
    "elevation of the turned object above the base [rad]"
    elevation::Float64
    "azimuth of the turned object around the base, from east towards north [rad]"
    azimuth::Float64
    "heading of the x axis of `body` in its tangential frame [rad]"
    heading::Float64
    "rate of `elevation` [rad/s]"
    elevation_vel::Float64
    "rate of `azimuth` [rad/s]"
    azimuth_vel::Float64
    "rate of turn about the radial through the turned object [rad/s]"
    turn_rate::Float64
    "the position `base_point` is moved to [m], `nothing` where `base_transform` is set"
    base_pos::Union{Nothing, MVector{3, Float64}}
    "the point moved to `base_pos`"
    base_point::Union{Nothing, Int}
    "the transform whose turned object is the base"
    base_transform::Union{Nothing, Int}
    "the points, weighted, whose position is the turned object, `nothing` for `body`"
    rot_point::Union{Nothing, RefPoints}
    "the body whose frame has `heading`, `nothing` for none"
    body::Union{Nothing, Int}
    "the points the transform moves"
    points::Vector{Int}
    "the bodies the transform moves"
    bodies::Vector{Int}
end

block_name(::Type{Transform}) = :transforms

"""
    Transform(; name, elevation, azimuth, heading, base_pos=nothing, base_point=nothing,
              base_transform=nothing, rot_point=nothing, body=nothing, elevation_vel=0.0,
              azimuth_vel=0.0, turn_rate=0.0, points=Int[], bodies=Int[])

A transform from its fields, angles in radians. Refuses one turning neither a `rot_point`
nor a `body`, one with both or neither of a `base_pos` and a `base_transform`, and a
`base_pos` without its `base_point`.
"""
function Transform(; name, elevation, azimuth, heading, base_pos=nothing,
                   base_point=nothing, base_transform=nothing, rot_point=nothing,
                   body=nothing, elevation_vel=0.0, azimuth_vel=0.0, turn_rate=0.0,
                   points=Int[], bodies=Int[])
    isnothing(rot_point) && isnothing(body) &&
        error("transform $name turns a rot_point or a body: give one")
    isnothing(base_pos) == isnothing(base_transform) &&
        error("transform $name has a base_pos or a base_transform: give one")
    !isnothing(base_pos) && isnothing(base_point) &&
        error("transform $name: a base_pos needs its base_point")
    return Transform(name, elevation, azimuth, heading, elevation_vel, azimuth_vel,
                     turn_rate, base_pos, base_point, base_transform, rot_point, body,
                     points, bodies)
end

"""
    Pose

Where the points and bodies of a system are: the position of each point [m], and a
position [m] fixed in each body and the rotation of its frame into the world, indexed as
the system's blocks. The transform functions move it in place.
"""
struct Pose{P <: AbstractVector, B <: AbstractVector, R <: AbstractVector}
    pos::P
    body_pos::B
    body_R::R
end

Base.copy(pose::Pose) = Pose(copy(pose.pos), copy(pose.body_pos), copy(pose.body_R))

"""
    copy(transform::Transform)

A new transform of the same values, its `base_pos`, `rot_point`, `points` and `bodies` its
own.
"""
Base.copy(transform::Transform) = copy_fields(transform)

"""
    Positions(rows)

The `pos_ENU` [m] of each of `rows` as a vector, read from and written to the row.
"""
struct Positions{R} <: AbstractVector{Vec3}
    rows::R
end
Base.size(positions::Positions) = size(positions.rows)
Base.getindex(positions::Positions, index::Int) = Vec3(positions.rows[index].pos_ENU)
function Base.setindex!(positions::Positions, pos, index::Int)
    positions.rows[index].pos_ENU .= pos
    return positions
end

"""The rotation into the world of the frame of each of `rows`, read from and written to its
`Q_KA2ENU`."""
struct Rotations{R} <: AbstractVector{Mat3}
    rows::R
end
Base.size(rotations::Rotations) = size(rotations.rows)
Base.getindex(rotations::Rotations, index::Int) =
    quaternion_to_rotation_matrix(rotations.rows[index].Q_KA2ENU)
function Base.setindex!(rotations::Rotations, R, index::Int)
    rotations.rows[index].Q_KA2ENU .= rotation_matrix_to_quaternion(R)
    return rotations
end

"""
    Pose(system::SystemDefinition)

The pose `system` stands in, each body at the centre of its own mass, read from and written
to its rows: moving the pose moves `system`, and `copy` takes a snapshot.
"""
Pose(system::SystemDefinition) =
    Pose(Positions(system.points), Positions(system.bodies), Rotations(system.bodies))

# ==================== TANGENTIAL FRAME ==================== #

"""
    calc_R_t_to_w(pos)

Rotation from the tangential frame at `pos` [m] into the world: z radial along `pos`, y
azimuthal and level, x towards elevation, `y × z`. The zenith branch is chosen with
`ifelse`, so `pos` may hold symbolic numbers.
"""
function calc_R_t_to_w(pos)
    radial = SVector{3}(pos) ./ sqrt(sum(abs2, pos))
    level = SVector(-pos[2], pos[1], zero(pos[3]))
    azimuthal = choose(max(abs(pos[1]), abs(pos[2])) < 1e-6, Vec3(0, 1, 0),
                       level ./ sqrt(sum(abs2, level)))
    return hcat(cross(azimuthal, radial), azimuthal, radial)
end

"""
    calc_heading(R_b_to_w, pos)

Heading [rad] of the frame `R_b_to_w` at `pos` [m] from the base: the angle of its x axis
in the tangential plane, from the elevation direction towards the azimuthal one; zero
with the nose towards the base.
"""
function calc_heading(R_b_to_w, pos)
    e_x_t = calc_R_t_to_w(pos)' * R_b_to_w[:, 1]
    return atan(e_x_t[2], e_x_t[1])
end

"""
    radial_direction(transform)

Unit vector in the world from a transform's base towards where its `elevation` and
`azimuth` put the turned object: `(cos el cos az, cos el sin az, sin el)`.
"""
function radial_direction(transform)
    (; elevation, azimuth) = transform
    return Vec3(cos(elevation) * cos(azimuth), cos(elevation) * sin(azimuth),
                sin(elevation))
end

"""
    spherical_spin(transform)

Angular velocity [rad/s] in the world of the rigid rotation about a transform's base its
`elevation_vel`, `azimuth_vel` and `turn_rate` describe, about the tangential `-y`, the
world's `z` and [`radial_direction`](@ref).
"""
function spherical_spin(transform)
    (; azimuth, elevation_vel, azimuth_vel, turn_rate) = transform
    return elevation_vel * Vec3(sin(azimuth), -cos(azimuth), 0) +
           azimuth_vel * Vec3(0, 0, 1) + turn_rate * radial_direction(transform)
end

# ==================== POSES ==================== #

"""Position [m] in `pose` of what `transform` turns."""
function turned_position(pose, transform)
    isnothing(transform.rot_point) && return pose.body_pos[transform.body]
    return ref_position(pose.pos, transform.rot_point)
end

"""Position [m] in `pose` of the base of `transform`, one of `transforms`: its base
point, or what its base transform turns."""
function base_position(pose, transforms, transform)
    isnothing(transform.base_transform) && return pose.pos[transform.base_point]
    return turned_position(pose, transforms[transform.base_transform])
end

"""Put the members of `transform` in `pose` at `shift` [m] from where they stand in
`before`."""
function shift_members!(pose, before, transform, shift)
    foreach(index -> pose.pos[index] = before.pos[index] + shift, transform.points)
    foreach(index -> pose.body_pos[index] = before.body_pos[index] + shift,
            transform.bodies)
    return nothing
end

"""
    turn_rotation(pose, transforms, transform) -> Mat3

Rotation [`turn!`](@ref) gives the members of `transform`, one of `transforms`, in `pose`:
the smallest one putting what it turns on its [`radial_direction`](@ref) from its base,
then about that radial until its `body` has its `heading`. Refuses a turned object at the
base, and warns at the zenith or nadir, where azimuth and heading are undefined.
"""
function turn_rotation(pose, transforms, transform)
    base_pos = base_position(pose, transforms, transform)
    rel_pos = turned_position(pose, transform) - base_pos
    norm(rel_pos) < 1e-6 && error(
        "transform $(transform.name): what it turns is at its base $base_pos, so it has " *
        "no elevation or azimuth")
    abs(abs(transform.elevation) - π / 2) < 1e-6 &&
        @warn "Transform $(transform.name): elevation " *
              "$(round(rad2deg(transform.elevation); digits=2))° is at the zenith or " *
              "nadir, where azimuth and heading are undefined."
    radial = radial_direction(transform)
    R = rotation_about(min_rotation(normalize(rel_pos), radial)...)
    isnothing(transform.body) && return R
    heading = calc_heading(R * pose.body_R[transform.body], radial)
    return rotation_about(radial, wrap2pi(transform.heading - heading)) * R
end

"""
    turn!(pose, transforms, transform) -> Mat3

Rotate the members of `transform`, one of `transforms`, in `pose`, bodies' frames
included, about its base by [`turn_rotation`](@ref), and return that rotation.
"""
function turn!(pose, transforms, transform)
    base_pos = base_position(pose, transforms, transform)
    R = turn_rotation(pose, transforms, transform)
    for index in transform.points
        pose.pos[index] = base_pos + R * (pose.pos[index] - base_pos)
    end
    for index in transform.bodies
        pose.body_pos[index] = base_pos + R * (pose.body_pos[index] - base_pos)
        pose.body_R[index] = R * pose.body_R[index]
    end
    return R
end

"""
    place_transforms!(pose::Pose, before::Pose, transforms)

Apply each of `transforms`, in order, to `pose`, which stands as `before`, a copy of it
with its tethers already at their stretched lengths: put its base point, a member or not,
at its `base_pos`, shift its members from `before` as far as its base has moved, and
[`turn!`](@ref) them about that base.
"""
function place_transforms!(pose::Pose, before::Pose, transforms)
    for transform in transforms
        isnothing(transform.base_transform) &&
            (pose.pos[transform.base_point] = transform.base_pos)
        shift_members!(pose, before, transform,
                       base_position(pose, transforms, transform) -
                       base_position(before, transforms, transform))
        turn!(pose, transforms, transform)
    end
    return pose
end

"""Move the KA frame of each of `wings` on a body as that body moved from `before` to
`after`."""
function carry_wings!(wings, before::Pose, after::Pose)
    for wing in wings
        (; body) = wing
        isnothing(body) && continue
        R = after.body_R[body] * before.body_R[body]'
        wing.pos_ENU .= after.body_pos[body] + R * (wing.pos_ENU - before.body_pos[body])
        wing.Q_KA2ENU .= rotation_matrix_to_quaternion(
            R * quaternion_to_rotation_matrix(wing.Q_KA2ENU))
    end
    return wings
end

"""
    reposition!(pose::Pose, transforms)

[`turn!`](@ref) the members of each of `transforms`, in order, to its current
`elevation`, `azimuth` and `heading` about its base where it stands in `pose`, without
moving that base. A chained transform is not carried with its base, as
[`place_transforms!`](@ref) carries it.
"""
function reposition!(pose::Pose, transforms)
    foreach(transform -> turn!(pose, transforms, transform), transforms)
    return pose
end

"""
    transform_velocities(pose::Pose, transforms) -> (point_vel, body_vel, body_spin)

The velocity [m/s] of each point and body position, and the angular velocity [rad/s] of
each body in the world, of the rigid rotation about its base ([`spherical_spin`](@ref))
each of `transforms` gives its members in `pose`; zero for what none moves. The members of
a chained transform get its own rotation alone, not its base's.
"""
function transform_velocities(pose::Pose, transforms)
    point_vel = fill(zero(Vec3), length(pose.pos))
    body_vel = fill(zero(Vec3), length(pose.body_pos))
    body_spin = fill(zero(Vec3), length(pose.body_pos))
    for transform in transforms
        base_pos = base_position(pose, transforms, transform)
        spin = spherical_spin(transform)
        for index in transform.points
            point_vel[index] = cross(spin, pose.pos[index] - base_pos)
        end
        for index in transform.bodies
            body_vel[index] = cross(spin, pose.body_pos[index] - base_pos)
            body_spin[index] = spin
        end
    end
    return point_vel, body_vel, body_spin
end
