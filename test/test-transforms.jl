# SPDX-FileCopyrightText: 2026 Bart van de Lint
# SPDX-License-Identifier: MIT

using KiteGeometry: base_position, calc_R_t_to_w, radial_direction, turn!, turn_rotation
using KiteUtils: KiteUtils, azimuth_east, calc_elevation, calc_heading
using LinearAlgebra: I, norm, normalize
using Symbolics: Symbolics, @variables
using YAML

include("helpers.jl")

"""The chained-transform system with `edit` applied to its parsed authoring YAML, loaded
and placed, and its transforms."""
function load_chained(edit=identity)
    set = kite_settings()
    data = YAML.load_file(joinpath(@__DIR__, "data", "chained_transforms.yaml"))
    edit(data)
    path = joinpath(mktempdir(), "chained_transforms.yaml")
    YAML.write_file(path, data)
    return with_default_model(:segments, "spring", SamSpring, SPRING_UNITS) do
        return load_authoring(path; set)
    end
end

"""The names of the `rows` at `indices`."""
row_names(indices, rows) = [rows[index].name for index in indices]

"""Tilt the kite of the chained system to 48° elevation and -35° heading."""
function tilt_kite!(transforms)
    kite_tilt = transforms[2]
    kite_tilt.elevation, kite_tilt.heading = deg2rad(48), deg2rad(-35)
    return transforms
end

"""Heading [rad] of the kite body of `pose`, in the sense of a transform's `heading`, in
the tangential frame of where its origin stands from the KCU."""
function kite_heading(pose)
    rel_pos = pose.pos[7] - pose.pos[2]
    return calc_heading(pose.body_R[1], calc_elevation(rel_pos), azimuth_east(rel_pos);
                        respos=false)
end

"""`data`, the chained system's YAML, with its kite tilted as [`tilt_kite!`](@ref)."""
function tilt_kite_row!(data)
    data["transforms"]["data"][2][2] = 48.0
    data["transforms"]["data"][2][4] = -35.0
    return data
end

@testset "each transform holds the points and bodies naming it" begin
    system, (main_tf, kite_tilt) = load_chained()
    @test row_names(main_tf.points, system.points) ==
          [:kcu, :nose, (Symbol("main_tether_point_", i) for i in 1:3)...]
    @test row_names(kite_tilt.points, system.points) ==
          [:top, :left, :right, :kite_origin]
    @test isempty(main_tf.bodies) && row_names(kite_tilt.bodies, system.bodies) == [:kite]
    @test kite_tilt.base_transform == 1 && kite_tilt.rot_point == [7 => 1.0]
    @test isnothing(main_tf.body) && kite_tilt.body == 1
    @test rad2deg(kite_tilt.heading) ≈ 25
end

@testset "a placed system placed again by the same transforms stays where it is" begin
    system, transforms = load_chained()
    pose = Pose(system)
    @test poses_agree(Pose(place!(system, transforms)), pose)
    @test poses_agree(reposition!(copy(pose), transforms), pose)
end

@testset "placing again at new angles is loading at them" begin
    system, transforms = load_chained()
    place!(system, tilt_kite!(transforms))
    @test poses_agree(Pose(system), Pose(first(load_chained(tilt_kite_row!))))
end

@testset "placing again carries a chained transform with its base" begin
    system, transforms = load_chained()
    main_tf, kite_tilt = transforms
    main_tf.elevation, main_tf.azimuth = deg2rad(40), deg2rad(-20)
    kite_rigid = norm(system.points[4].pos_ENU - system.points[7].pos_ENU)
    pose = Pose(place!(system, transforms))
    ground, kcu, kite_origin = pose.pos[1], pose.pos[2], pose.pos[7]
    @test normalize(kcu - ground) ≈ radial_direction(main_tf)
    @test normalize(kite_origin - kcu) ≈ radial_direction(kite_tilt)
    @test kite_heading(pose) ≈ kite_tilt.heading
    @test norm(pose.pos[4] - kite_origin) ≈ kite_rigid
end

@testset "placing puts a base point no transform moves at its base_pos" begin
    base_pos = [5.0, -3.0, 100.0]
    system, transforms = load_chained() do data
        data["transforms"]["data"][1][8] = base_pos
    end
    pose = Pose(system)
    ground, kcu = pose.pos[1], pose.pos[2]
    @test ground == base_pos
    @test kcu - ground ≈ 42 * radial_direction(transforms[1])
    @test poses_agree(Pose(place!(copy(system), transforms)), pose)
end

"""`data`, the chained system's YAML, with both transforms based on the ground at
`base_pos`."""
function share_ground!(data, base_pos)
    for row in data["transforms"]["data"]
        row[8:10] = [base_pos, "ground", nothing]
    end
    return data
end

"""`data`, the chained system's YAML, its kite turned first, about the control unit at
`base_pos`, which the second transform moves."""
function turn_kite_first!(data, base_pos)
    rows = data["transforms"]["data"]
    rows[2][8:10] = [base_pos, "kcu", nothing]
    reverse!(rows)
    return data
end

@testset "a transform places its members alike after one based on a point it moves" begin
    base_pos = [5.0, -3.0, 100.0]
    system, transforms = load_chained(data -> turn_kite_first!(data, base_pos))
    reference, (main_tf, _) = load_chained()
    @test Pose(system).pos[main_tf.points] ≈ Pose(reference).pos[main_tf.points]
    @test system.points[:kite_origin].pos_ENU - base_pos ≈
          norm([0.3, 0.0, 2.0]) * radial_direction(transforms[1])
end

"""`data`, the chained system's YAML, its ground at `base_pos` and fixed in a pad no
transform moves, its tether left at its 40 m."""
function ground_on_pad!(data, base_pos)
    data["points"]["data"][1][3:4] = ["BODY_STATIC", "pad"]
    data["tethers"]["data"][1][7] = nothing
    push!(data["bodies"]["data"], ["pad", [0.0, 1.0, -0.5], 5.0, [1.0, 1.0, 1.0], nothing])
    data["transforms"]["data"][1][8] = base_pos
    return data
end

@testset "placing carries a body no transform moves with the base point fixed in it" begin
    base_pos = [5.0, -3.0, 100.0]
    system, transforms = load_chained(data -> ground_on_pad!(data, base_pos))
    pose = Pose(system)
    @test pose.pos[1] ≈ base_pos
    @test pose.body_pos[2] ≈ base_pos + [0.0, 1.0, -0.5]
    @test pose.pos[2] - pose.pos[1] ≈ 40 * radial_direction(transforms[1])
    @test poses_agree(Pose(place!(copy(system), transforms)), pose)
end

@testset "transforms sharing a base point each turn their members about it" begin
    system, transforms = load_chained(data -> share_ground!(data, [5.0, -3.0, 100.0]))
    ground, kcu, kite_origin = (system.points[index].pos_ENU for index in (1, 2, 7))
    @test kcu - ground ≈ 42 * radial_direction(transforms[1])
    @test kite_origin - ground ≈ norm([0.3, 0.0, 44.0]) * radial_direction(transforms[2])
end

"""`data`, the chained system's YAML, its 40 m tether authored at its stretched 42 m."""
function author_stretched!(data)
    for row in data["points"]["data"]
        row[1] == "ground" || (row[2] += [0.0, 0.0, 2.0])
    end
    only(data["bodies"]["data"])[2] += [0.0, 0.0, 2.0]
    return data
end

@testset "a chained kite lands alike, its tether stretched or authored stretched" begin
    system, _ = load_chained()
    @test poses_agree(Pose(system), Pose(first(load_chained(author_stretched!))))
    @test norm(system.points[:kite_origin].pos_ENU - system.points[:kcu].pos_ENU) ≈
          norm([0.3, 0.0, 2.0])
end

"""`data`, the chained system's YAML, its kite's points fixed in the kite body and named
by no transform."""
function kite_points_in_no_transform!(data)
    foreach(row -> row[5] = nothing, data["points"]["data"][4:7])
    return data
end

@testset "a transform turns points fixed in a body it moves, members or not" begin
    system, _ = load_chained(kite_points_in_no_transform!)
    @test poses_agree(Pose(system), Pose(first(load_chained())))
end

"""`data`, the chained system's YAML, with its first transform at `azimuth` [deg]."""
function set_main_azimuth!(data, azimuth)
    data["transforms"]["data"][1][3] = azimuth
    return data
end

@testset "azimuth runs anti-clockwise, from east towards north" begin
    system, transforms = load_chained(data -> set_main_azimuth!(data, 30.0))
    kcu = system.points[2].pos_ENU
    @test atan(kcu[2], kcu[1]) ≈ deg2rad(30)

    main_tf = transforms[1]
    main_tf.elevation, main_tf.azimuth = 0.0, deg2rad(90)
    place!(system, transforms)
    @test normalize(system.points[2].pos_ENU) ≈ [0, 1, 0] atol=1e-12
end

@testset "azimuth_vel moves an object by the rate of change of atan(y, x)" begin
    system, transforms = load_chained(data -> set_main_azimuth!(data, 30.0))
    main_tf = transforms[1]
    main_tf.azimuth_vel = deg2rad(2)
    main_tf.elevation_vel = main_tf.turn_rate = 0.0
    pose = Pose(system)
    kcu, kcu_vel = pose.pos[2], transform_velocities(pose, transforms)[1][2]
    dt = 1e-5
    ahead, behind = kcu + dt * kcu_vel, kcu - dt * kcu_vel
    @test (atan(ahead[2], ahead[1]) - atan(behind[2], behind[1])) / 2dt ≈
          main_tf.azimuth_vel rtol=1e-6
end

@testset "repositioning turns each transform to its angles about its base" begin
    system, transforms = load_chained()
    pose = reposition!(Pose(system), tilt_kite!(transforms))
    kcu, kite_origin = pose.pos[2], pose.pos[7]
    @test pose.pos[2] == system.points[2].pos_ENU
    @test normalize(kite_origin - kcu) ≈ radial_direction(transforms[2])
    @test kite_heading(pose) ≈ deg2rad(-35)
end

"""The kite body's frame once the chained system is placed with its kite at `elevation`
[deg] above the KCU."""
function kite_frame_at(elevation)
    system, transforms = load_chained()
    transforms[2].elevation = deg2rad(elevation)
    return Pose(place!(system, transforms)).body_R[1]
end

@testset "a heading body turns smoothly through the zenith" begin
    @test norm(kite_frame_at(90.1) - kite_frame_at(89.9)) < 0.01
end

@testset "turn! moves each transform's members by the rotation turn_rotation gives" begin
    system, transforms = load_chained()
    pose = copy(Pose(system))
    for transform in tilt_kite!(transforms)
        before = copy(pose)
        R = turn_rotation(pose, transforms, transform)
        base_pos = base_position(pose, transforms, transform)
        @test turn!(pose, transforms, transform) == R
        @test R' * R ≈ I
        (; points, bodies) = transform
        @test pose.pos[points] ≈
              [base_pos + R * (position - base_pos) for position in before.pos[points]]
        @test pose.body_R[bodies] ≈ [R * body_R for body_R in before.body_R[bodies]]
    end
    @test poses_agree(pose, reposition!(Pose(system), transforms))
end

@testset "the tangential frame of a symbolic position is the numeric one" begin
    @variables x y z
    traced = first(Symbolics.build_function(calc_R_t_to_w([x, y, z]), [x, y, z];
                                            expression=Val(false)))
    for pos in ([30.0, -40.0, 120.0], [0.0, 0.0, 100.0], [1e-7, -1e-7, 50.0])
        @test traced(pos) ≈ calc_R_t_to_w(pos) atol=1e-12
    end
end

"""`data`, the chained system's YAML, with its first transform turning no point."""
function unturn_main!(data)
    data["transforms"]["data"][1][11] = nothing
    return data
end

@testset "a transform turning neither a point nor a body is refused" begin
    @test_throws "turns a rot_point or a body: give one" load_chained(unturn_main!)
end

"""`pose` repositioned with every one of `transforms` advanced by its rates for `dt` [s]."""
function advanced(pose, transforms, dt)
    for transform in transforms
        transform.elevation += transform.elevation_vel * dt
        transform.azimuth += transform.azimuth_vel * dt
        transform.heading += transform.turn_rate * dt
    end
    moved = reposition!(copy(pose), transforms)
    for transform in transforms
        transform.elevation -= transform.elevation_vel * dt
        transform.azimuth -= transform.azimuth_vel * dt
        transform.heading -= transform.turn_rate * dt
    end
    return moved
end

@testset "transform velocities are the rate of change of the pose" begin
    for moving in 1:2
        system, transforms = load_chained()
        held = transforms[3 - moving]
        held.elevation_vel = held.azimuth_vel = held.turn_rate = 0.0
        # main_tf heads no body: reposition! turns it without roll, its azimuth spin rolls
        main_tf, kite_tilt = transforms
        main_tf.azimuth_vel, kite_tilt.azimuth_vel = 0.0, moving == 2 ? deg2rad(-1.5) : 0.0
        pose = Pose(system)
        point_vel, body_vel, body_spin = transform_velocities(pose, transforms)
        dt = 3e-3
        ahead, behind = advanced(pose, transforms, dt), advanced(pose, transforms, -dt)
        (; points, bodies) = transforms[moving]
        @test all(isapprox.((ahead.pos - behind.pos)[points] / 2dt, point_vel[points];
                            atol=1e-6))
        @test all(isapprox.((ahead.body_pos - behind.body_pos)[bodies] / 2dt,
                            body_vel[bodies]; atol=1e-6))
        @test iszero(point_vel[1])
        @test iszero(body_spin[1]) == (moving == 1)
    end
end

@testset "calc_heading is KiteUtils' alone" begin
    probe = Module()
    Core.eval(probe, :(using KiteUtils, KiteGeometry))
    @test Core.eval(probe, :calc_heading) === KiteUtils.calc_heading
end
