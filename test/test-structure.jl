# SPDX-FileCopyrightText: 2026 Bart van de Lint
# SPDX-License-Identifier: MIT

using KiteGeometry: AWESIO_VERSION, BLOCKS, REFERENCES, NameRef, connectivity_sha
using JSON
using OrderedCollections: OrderedDict
using StaticArrays: MVector, SVector
using YAML

include("helpers.jl")
"""The blocks whose V3 stand-ins stay registered through this file: all but tubes, whose
models its tests register themselves."""
const STAND_IN_BLOCKS = filter(!=(:tubes), keys(SAM_MODELS))
register_v3_models!(STAND_IN_BLOCKS)

struct TestBeam <: AbstractModel
    EA::Float64
    EI::Float64
end

"""A tube model with a column of names."""
struct NamedBeam <: AbstractModel
    neighbours::Vector{NameRef}
end

"""A tube model whose type parameter `A` none of its columns name."""
struct TaggedBeam{A} <: AbstractModel
    EA::Float64
end
TaggedBeam(EA) = TaggedBeam{:stiff}(EA)

"""A damping law of the test's own, written as a table naming it."""
struct LinearDamping
    coefficient::Float64
end
KiteGeometry.document_cell(damping::LinearDamping) =
    OrderedDict{String, Any}("law" => "linear", "coefficient" => damping.coefficient)

"""A tube model whose column `damping` holds a `LinearDamping`, read from its table."""
struct DampedBeam{D} <: AbstractModel
    damping::D
end
DampedBeam(table::AbstractDict) = DampedBeam(LinearDamping(table["coefficient"]))

struct StiffBeam <: AbstractModel
    EA::Float64
end

struct ShadowingBeam <: AbstractModel
    diameter::Float64
end

"""A tube model with a field of its own beside its columns `EA` and `EI`."""
mutable struct LinkedBeam <: AbstractModel
    EA::Float64
    EI::Float64
    scratch::Vector{Float64}
end
LinkedBeam(EA, EI) = LinkedBeam(EA, EI, Float64[])
KiteGeometry.model_columns(::Type{LinkedBeam}) = (:EA, :EI)

"""The V3 beam document, its tubes carrying only the schema's columns."""
function fixture_document()
    document = YAML.load_file(FIXTURE; dicttype=OrderedDict{String, Any})
    tubes = document["tubes"]
    schema = findall(header -> Symbol(header) in fieldnames(Tube), tubes["headers"])
    tubes["headers"], tubes["units"] = tubes["headers"][schema], tubes["units"][schema]
    tubes["data"] = [row[schema] for row in tubes["data"]]
    return document
end

"""`f()` with `TestBeam` registered as the tube model `test_beam`."""
function with_test_beam(f)
    register_model!(:tubes, "test_beam", TestBeam, ("N", "N*m^2"))
    try
        return f()
    finally
        unregister_model!(:tubes, "test_beam")
    end
end

"""The fixture with tube columns `model`, `EA` and `EI`: odd tubes the registered
`test_beam`, even ones no model."""
function modelled_document()
    document = fixture_document()
    tubes = document["tubes"]
    push!(tubes["headers"], "model", "EA", "EI")
    push!(tubes["units"], "-", "N", "N*m^2")
    for (i, row) in enumerate(tubes["data"])
        push!(row, (isodd(i) ? ("test_beam", 2e5, 40.0) : (nothing, nothing, nothing))...)
    end
    return document
end

"""The segment `line` from the anchor to `kite`."""
function line_segment(kite="kite")
    return Segment(; name="line", points=("anchor", kite), rest_length=100, diameter=0.004)
end

function small_system(; kwargs...)
    metadata = Metadata(; name="small", n_points=2, connectivity_sha="0"^64)
    points = [Point(; name="anchor", fixed=true, pos_ENU=[0, 0, 0]),
              Point(; name="kite", pos_ENU=[0, 0, 100])]
    return SystemDefinition(; metadata, points, segments=[line_segment()], kwargs...)
end

@testset "every component builds from the vendored example" begin
    document = fixture_document()
    system = with_v3_models(() -> load_structure(FIXTURE), (:tubes,))
    for block in keys(BLOCKS)
        @test length(getfield(system, block)) == length(document[String(block)]["data"])
    end
    @test system.metadata.n_points == length(system.points)
    point = system.points[1]
    @test !point.fixed
    @test system.bodies[point.body].name == Symbol(document["points"]["data"][1][3])
    @test system.materials[system.segments[1].material].law == "linear"
    @test system.materials[system.tubes[1].material].parameters["C19"] == 0.0918
    @test point.pos_ENU isa MVector{3, Float64}
    @test !any(tube -> tube isa Tube{NoModel}, system.tubes)
    face = system.canopy_faces[1]
    @test system.wings[face.wing].name == Symbol(document["canopy_faces"]["data"][1][2])
    @test system.spanwise_stations[1].wing == face.wing
    @test system.wings[face.wing].Q_KA2ENU == [1, 0, 0, 0]
    @test isempty(system.extras)
end

@testset "both awesIO V3 documents write back equal, through YAML and JSON as well" begin
    with_v3_models((:tubes,)) do
        for path in FIXTURES
            document = YAML.load_file(path; dicttype=OrderedDict{String, Any})
            system = load_structure(path)
            @test structure_document(system) == document
            @test structure_document(yaml_round_trip(system)) == document
            @test structure_document(json_round_trip(system)) == document
            written = KiteGeometry.definition(to_json(system), to_json(system_document(system)))
            @test structure_document(written) == document
        end
    end
end

@testset "an optional column a document leaves out is written back left out" begin
    document = fixture_document()
    points = document["points"]
    column = findfirst(==("extra_mass"), points["headers"])
    foreach(cells -> deleteat!(cells, column), (points["headers"], points["units"]))
    foreach(row -> deleteat!(row, column), points["data"])
    system = read_document(document)
    @test all(point -> isnothing(point.extra_mass), system.points)
    @test structure_document(system) == document
end

@testset "a position in the world is put into a wing's KA frame" begin
    wing = Wing(; name="wing", pos_ENU=[3, 4, 50],
                Q_KA2ENU=[0.7071067811865476, 0, 0, 0.7071067811865476])
    @test isapprox(pos_KA(wing, [3, 6, 51]), [2, 0, 1]; atol=1e-12)
    @test pos_KA(Wing(; name="wing", pos_ENU=[0, 0, 100]), [1, 2, 103]) == [1, 2, 3]
end

@testset "connectivity_sha hashes the schema's worked examples" begin
    @test connectivity_sha((8, [(1, 2), (2, 3), (3, 4), (4, 5), (4, 7)])) ==
          "d98529e23af6047ce9f49f172743d5dcef053f6a768a3b53de6d47260afd60b7"
    @test connectivity_sha((3, [(1, 2), (2, 3)]), (2, [(1, 2)]), (1, [[1, 2, 3]])) ==
          "1f9a31aca7b6d655aaae4f5de9872d3fd489f907f90316e8f33e3125b1fd18ea"
end

@testset "the writer gives the connectivity of the system's own tables" begin
    document = structure_document(small_system())
    @test document["metadata"]["connectivity_sha"] ==
          "d515a8af37debb0d04e7718442eac3160b21b2aac4546bba68e5aefcab5c68da"
    @test structure_document(SystemDefinition(document, system_document(small_system()))) ==
          document
end

@testset "a connectivity_sha that does not describe the document is refused" begin
    document = fixture_document()
    document["metadata"]["connectivity_sha"] = "0"^64
    @test_throws "connectivity_sha" read_document(document)
    document = fixture_document()
    reverse!(document["points"]["data"])
    @test_throws "connectivity_sha" read_document(document)
end

"""The fixture as written against awesIO `version`."""
function versioned_document(version)
    document = fixture_document()
    document["metadata"]["awesIO_version"] = version
    return document
end

@testset "another major awesIO version is refused, another minor warns" begin
    @test_throws "1.0.0" read_document(versioned_document("1.0.0"))
    @test_throws "2.0.0" KiteGeometry.definition(JSON.json(versioned_document("2.0.0")),
                                                        JSON.json(v3_system_document()))
    system = @test_logs (:warn, r"0.2.0") read_document(versioned_document("0.2.0"))
    @test system.metadata.awesIO_version == "0.2.0"
    @test_logs read_document(versioned_document("0.1.3"))
    @test_throws ArgumentError read_document(versioned_document(1.0))
    document = fixture_document()
    delete!(document["metadata"], "awesIO_version")
    @test_throws ArgumentError read_document(document)
end

@testset "every reference column names the block it refers into" begin
    reference_types = (NameRef, Union{Nothing, NameRef}, NTuple{2, NameRef},
                       Vector{NameRef}, Union{Nothing, NameRef, Material})
    for (block, T) in pairs(BLOCKS), field in fieldnames(T)
        refers = fieldtype(Base.unwrap_unionall(T), field) in reference_types
        @test refers == haskey(REFERENCES, (block, field))
    end
end

@testset "model columns and extra blocks come back as they were written" begin
    document = modelled_document()
    document["aero_mesh"] = OrderedDict{String, Any}("panels" => 40)
    system = with_test_beam(() -> read_document(document))
    @test system.tubes[1] isa Tube{TestBeam}
    @test system.tubes[2] isa Tube{NoModel}
    @test collect(keys(system.extras)) == ["aero_mesh"]
    written = with_test_beam(() -> structure_document(system))
    @test written == document
    @test collect(keys(written)) == collect(keys(document))
end

@testset "a static vector is written as a plain vector cell" begin
    @test document_cell(SVector(1.0, 2.0, 3.0)) isa Vector{Float64}
    @test document_cell(MVector(1.0, 0.0, 0.0, 0.0)) isa Vector{Float64}
    @test document_cell([SVector(1, 2), SVector(3, 4)]) isa Vector{Vector{Int}}
end

@testset "a tuple is written as a plain list cell" begin
    @test document_cell((:le, 2)) == ["le", 2]
end

@testset "a model column of names reads Symbols and writes strings" begin
    document = fixture_document()
    tubes = document["tubes"]
    push!(tubes["headers"], "model", "neighbours")
    push!(tubes["units"], "-", "-")
    foreach(row -> push!(row, "named_beam", ["le", "te"]), tubes["data"])
    register_model!(:tubes, "named_beam", NamedBeam, ("-",))
    try
        system = read_document(document)
        @test system.tubes[1].neighbours == [:le, :te]
        @test structure_document(system) == document
    finally
        unregister_model!(:tubes, "named_beam")
    end
end

@testset "a row whose model is an instance of a registered parametric model writes" begin
    document = fixture_document()
    tubes = document["tubes"]
    push!(tubes["headers"], "model", "EA")
    push!(tubes["units"], "-", "N")
    foreach(row -> push!(row, "tagged_beam", 1.0e5), tubes["data"])
    register_model!(:tubes, "tagged_beam", TaggedBeam, ("N",))
    try
        system = read_document(document)
        @test system.tubes[1].model isa TaggedBeam{:stiff}
        @test structure_document(system) == document
    finally
        unregister_model!(:tubes, "tagged_beam")
    end
end

@testset "a model column of a tool's own type writes its table to YAML and JSON" begin
    document = fixture_document()
    tubes = document["tubes"]
    push!(tubes["headers"], "model", "damping")
    push!(tubes["units"], "-", "-")
    damping = OrderedDict{String, Any}("law" => "linear", "coefficient" => 0.1)
    foreach(row -> push!(row, "damped_beam", damping), tubes["data"])
    register_model!(:tubes, "damped_beam", DampedBeam, ("-",))
    try
        system = read_document(document)
        @test system.tubes[1].damping == LinearDamping(0.1)
        @test structure_document(system) == document
        @test yaml_round_trip(system).tubes[1].damping == LinearDamping(0.1)
        @test json_round_trip(system).tubes[1].damping == LinearDamping(0.1)
    finally
        unregister_model!(:tubes, "damped_beam")
    end
end

"""The modelled fixture with a `colour` column no model names, and an unregistered model
named in the second tube."""
function unread_document()
    document = modelled_document()
    tubes = document["tubes"]
    push!(tubes["headers"], "colour")
    push!(tubes["units"], "-")
    foreach(row -> push!(row, "red"), tubes["data"])
    tubes["data"][2][end - 3] = "unknown_beam"
    return document
end

@testset "a filled column no schema field or registered model names is refused" begin
    @test_throws "colour, model" with_test_beam(() -> read_document(unread_document()))
    document = unread_document()
    foreach(row -> row[end] = nothing, document["tubes"]["data"])
    @test_throws "tubes columns model" with_test_beam(() -> read_document(document))
end

@testset "strict=false drops those columns with a warning, and the model is no model" begin
    system = @test_logs (:warn, r"colour, model") with_test_beam(
        () -> read_document(unread_document(); strict=false))
    @test system.tubes[1] isa Tube{TestBeam}
    @test system.tubes[2] isa Tube{NoModel}
    @test with_test_beam(() -> structure_document(system)) == modelled_document()
end

@testset "a model column absent or in another unit is refused" begin
    document = modelled_document()
    document["tubes"]["units"][end - 1] = "kN"
    @test_throws ArgumentError with_test_beam(() -> read_document(document))
    document = modelled_document()
    pop!(document["tubes"]["headers"])
    pop!(document["tubes"]["units"])
    foreach(pop!, document["tubes"]["data"])
    @test_throws ArgumentError with_test_beam(() -> read_document(document))
end

@testset "a model's columns are its fields, reached through the component" begin
    system = with_test_beam(() -> read_document(modelled_document()))
    tube = system.tubes[1]
    @test tube.model == TestBeam(2e5, 40.0)
    @test tube.EA == 2e5
    @test :EI in propertynames(tube)
    built = Tube(; name="le", bodies=("a", "b"), diameter=0.1, pressure=3e4,
                 model=TestBeam(1, 2))
    @test built isa Tube{TestBeam}
    @test built.EI == 2
end

"""`f()` with `LinkedBeam` registered as the tube model `test_beam`."""
function with_linked_beam(f)
    register_model!(:tubes, "test_beam", LinkedBeam, ("N", "N*m^2"))
    try
        return f()
    finally
        unregister_model!(:tubes, "test_beam")
    end
end

@testset "a model's fields beyond its columns are neither read nor written" begin
    document = modelled_document()
    system = with_linked_beam(() -> read_document(document))
    tube = system.tubes[1]
    @test tube.model isa LinkedBeam
    @test isempty(tube.scratch)
    push!(tube.scratch, 1.0)
    @test with_linked_beam(() -> structure_document(system)) == document
end

@testset "a row's fields and its model's are set in place" begin
    system = with_linked_beam(() -> read_document(modelled_document()))
    point = system.points[1]
    point.extra_mass = 2.5
    point.pos_ENU .= [1, 2, 3]
    @test point.extra_mass == 2.5
    @test point.pos_ENU == [1, 2, 3]
    tube = system.tubes[1]
    tube.EA = 3e5
    @test tube.model.EA == 3e5
    written = with_linked_beam(() -> structure_document(system))
    @test written["points"]["data"][1][4] == [1, 2, 3]
    @test written["tubes"]["data"][1][end - 1] == 3e5
end

@testset "writing a copy's model, of a definition or a row, leaves the original's alone" begin
    system = with_linked_beam(() -> read_document(modelled_document()))
    document = with_linked_beam(() -> structure_document(system))
    original = system.tubes[1]
    for tube in (copy(system).tubes[1], copy(original))
        @test tube.model == original.model
        tube.EA = 3e5
        push!(tube.scratch, 1.0)
        @test (original.EA, original.scratch) == (document["tubes"]["data"][1][end - 1], [])
    end
    @test with_linked_beam(() -> structure_document(system)) == document
end

allocated_mass_read(point) = @allocated point.extra_mass
allocated_mass_write(point, mass) = @allocated point.extra_mass = mass
allocated_stiffness_read(tube) = @allocated tube.EA
allocated_stiffness_write(tube, stiffness) = @allocated tube.EA = stiffness

@testset "a row's property is read and written as its field, allocating nothing" begin
    point = Point(; name="free", pos_ENU=[0, 0, 0], extra_mass=1.5)
    tube = Tube(; name="le", bodies=("a", "b"), diameter=0.1, pressure=3e4,
                model=LinkedBeam(2e5, 40.0))
    for _ in 1:2
        allocated_mass_read(point), allocated_mass_write(point, 2.5)
        allocated_stiffness_read(tube), allocated_stiffness_write(tube, 3e5)
    end
    @test allocated_mass_read(point) == 0
    @test allocated_mass_write(point, 2.5) == 0
    @test allocated_stiffness_read(tube) == 0
    @test allocated_stiffness_write(tube, 3e5) == 0
end

@testset "rows and models are equal, and hash alike, where every field is" begin
    one, other = with_v3_models((:tubes,)) do
        return load_structure(FIXTURE), load_structure(FIXTURE)
    end
    @test one.points == other.points
    @test hash(one.points[1]) == hash(other.points[1])
    other.points[1].extra_mass = something(one.points[1].extra_mass, 0.0) + 1
    @test one.points[1] != other.points[1]
    @test LinkedBeam(1, 2) == LinkedBeam(1, 2)
end

@testset "a table without a model column reads the block's default model" begin
    document = fixture_document()
    tubes = document["tubes"]
    push!(tubes["headers"], "EA", "EI")
    push!(tubes["units"], "N", "N*m^2")
    foreach(row -> push!(row, 2e5, 40.0), tubes["data"])
    register_model!(:tubes, "test_beam", TestBeam, ("N", "N*m^2"); default=true)
    try
        system = read_document(document)
        @test all(tube -> tube.model == TestBeam(2e5, 40.0), system.tubes)
        @test structure_document(system) == document
    finally
        unregister_model!(:tubes, "test_beam")
    end
end

@testset "a model whose fields shadow the component's is refused" begin
    @test_throws ArgumentError register_model!(:tubes, "shadowing", ShadowingBeam, ("m",))
end

@testset "a model registered without one unit per field is refused" begin
    @test_throws ArgumentError register_model!(:tubes, "test_beam", TestBeam, ("N",))
end

@testset "a field of one number or one per axis takes either" begin
    field = Union{Nothing, Float64, Vector{Float64}}
    @test KiteGeometry.to_field(field, 2) === 2.0
    @test KiteGeometry.to_field(field, [1, 2, 3]) == [1.0, 2.0, 3.0]
    @test isnothing(KiteGeometry.to_field(field, nothing))
end

@testset "names in, indices held" begin
    system = small_system(;
        tethers=[Tether(; name="main", start_point="anchor", end_point=2,
                        segments=["line"])])
    @test system.segments[1].points == (1, 2)
    @test system.tethers[1].start_point == 1
    @test system.tethers[1].segments == [1]
    @test_throws ArgumentError small_system(; rudders=[])
end

@testset "a reference that does not resolve is refused naming its row and column" begin
    @test_throws ArgumentError(
        "tethers row main, column start_point: no points named ground") small_system(;
        tethers=[Tether(; name="main", start_point="ground", end_point=2,
                        segments=["line"])])
    @test_throws ArgumentError(
        "tethers row main, column start_point: no points at index 3") small_system(;
        tethers=[Tether(; name="main", start_point=3, end_point=2, segments=[1])])
    @test_throws ArgumentError(
        "segments row line, column points: no points named nowhere") SystemDefinition(;
        small_system().metadata, small_system().points, segments=[line_segment("nowhere")])
end

@testset "a block's rows are found by their name as well as their position" begin
    system = small_system()
    @test system.points[:kite] === system.points["kite"] === system.points[2]
    @test haskey(system.points, :anchor) && !haskey(system.points, :ground)
    @test_throws KeyError system.points[:ground]
    push!(system.segments, Segment(; name="spare", points=(1, 2)))
    @test system.segments[:spare].points == (1, 2)
end

@testset "a write giving two rows one name is refused and changes nothing" begin
    system = small_system()
    @test_throws "const field" system.points[2].name = :anchor
    @test_throws "two points are named anchor" system.points[2] =
                                                  Point(; name="anchor", pos_ENU=[0, 0, 1])
    @test system.points[:kite] === system.points[2]
    @test_throws "two segments are named line" push!(system.segments,
                                                     Segment(; name="line", points=(1, 2)))
    @test length(system.segments) == 1
end

"""A run's record: named, and no row of any block."""
struct RunRecord
    name::Symbol
    tension::Float64
end

"""A record whose name can change in place."""
mutable struct RenamableRecord
    name::Symbol
end

"""A record counting the reads of its name in `reads`."""
struct CountedRecord
    name::Symbol
    reads::Base.RefValue{Int}
end
function Base.getproperty(record::CountedRecord, field::Symbol)
    field === :name && (getfield(record, :reads)[] += 1)
    return getfield(record, field)
end

function run_records()
    return Rows([RunRecord(:front, 1.0), RunRecord(:middle, 2.0), RunRecord(:back, 3.0)])
end
allocated_lookup(rows, name) = @allocated rows[name]

@testset "rows of a type no block holds are read by name and by position" begin
    records = run_records()
    @test records[:middle] === records["middle"] === records[2]
    @test KiteGeometry.row_index(records, :back) == 3
    @test KiteGeometry.row_index(records, "back") == 3
    @test haskey(records, :front) && !haskey(records, :rear)
    @test_throws KeyError records[:rear]
    @test findfirst(record -> record.name == :back, records) == 3
    records[:back] = RunRecord(:back, 4.0)
    @test records[3].tension == 4.0
end

@testset "an element is refused unless a Symbol names it for good" begin
    @test_throws "named by a Symbol, not nothing" Rows([(; name=nothing)])
    @test_throws "named by a Symbol, not 7" Rows([(; name=7)])
    @test_throws "const field" Rows([RenamableRecord(:front)])
    @test_throws "const field" push!(Rows{Any}(), RenamableRecord(:front))
end

@testset "a lookup follows every change of the rows" begin
    elements = [RunRecord(:front, 1.0), RunRecord(:middle, 2.0), RunRecord(:back, 3.0)]
    records = Rows(elements)
    push!(elements, RunRecord(:tail, 0.0))
    @test length(records) == 3
    push!(records, RunRecord(:tail, 5.0))
    @test records[:tail] === records[4]
    deleteat!(records, 1)
    @test KiteGeometry.row_index(records, :tail) == 3 && !haskey(records, :front)
    insert!(records, 1, RunRecord(:nose, 6.0))
    @test KiteGeometry.row_index(records, :back) == 3
    @test_throws BoundsError insert!(records, 9, RunRecord(:far, 0.0))
    @test !haskey(records, :far)
    records[1] = RunRecord(:bow, 7.0)
    @test records[:bow] === records[1] && !haskey(records, :nose)
    append!(records, [RunRecord(:wake, 8.0)])
    @test records[:wake] === records[5]
    @test_throws "two RunRecord are named wake" reverse!(records)
    @test KiteGeometry.row_index(records, :wake) == 5 && records[1].name == :bow
    deleteat!(records, 2:5)
    @test !haskey(records, :wake) && records[:bow] === records[1]
    empty!(records)
    @test !haskey(records, :bow)
end

@testset "two records of one name are refused, naming their type" begin
    @test_throws "two RunRecord are named back" run_records()[1] = RunRecord(:back, 9.0)
end

@testset "a name lookup reads no row's name and allocates nothing" begin
    reads = Ref(0)
    counted = Rows([CountedRecord(name, reads) for name in (:front, :middle, :back)])
    reads[] = 0
    counted[:front], counted[:back]
    @test reads[] == 0
    records = run_records()
    records[:front]
    @test allocated_lookup(records, :back) == 0
end

@testset "metadata by keyword defaults to this awesIO version and an empty checksums" begin
    @test Metadata(; name="small", n_points=2) ==
          Metadata("small", "", "", AWESIO_VERSION, "structure_schema.yml", 2, "", "", "")
end

@testset "a point count the points disagree with is refused" begin
    points = small_system().points
    metadata = Metadata(; name="small", n_points=3, connectivity_sha="0"^64)
    @test_throws ArgumentError SystemDefinition(; metadata, points)
end

@testset "a system holding names still writes them" begin
    system = small_system()
    held_names = SystemDefinition(system.metadata, system.system_metadata, system.materials,
                                  system.system_tethers, system.points, [line_segment()],
                                  system.spanwise_stations, system.pulleys, system.tethers,
                                  system.winches, system.wings, system.canopy_faces,
                                  system.bodies, system.tubes, system.extras,
                                  system.system_extras)
    @test structure_document(held_names) == structure_document(system)
    held_names.segments[1] = line_segment("nowhere")
    @test_throws "no points named nowhere" structure_document(held_names)
end

@testset "a material whose parameter is a callable is refused by the system writer" begin
    law = OrderedDict{String, Any}("unit_stiffness" => x -> x)
    system = small_system(; materials=[Material(; name=:line, law="unit_stiffness",
                                                parameters=law)])
    message = "materials row line, column parameters"
    @test_throws message system_document(system)
end

@testset "models giving one column two units are refused on writing" begin
    tubes = [Tube(; name="le", bodies=("a", "b"), model=TestBeam(1, 2)),
             Tube(; name="te", bodies=("a", "b"), model=StiffBeam(3))]
    system = small_system(; bodies=[Body(; name="a", pos_ENU=[0, 0, 0]),
                                    Body(; name="b", pos_ENU=[0, 0, 1])], tubes)
    register_model!(:tubes, "stiff_beam", StiffBeam, ("kN",))
    try
        @test_throws ArgumentError with_test_beam(() -> structure_document(system))
    finally
        unregister_model!(:tubes, "stiff_beam")
    end
end

@testset "constructors fill in the defaults" begin
    point = Point(; name="kite", pos_ENU=[0, 0, 100])
    @test !point.fixed
    @test isnothing(point.body)
    @test isnothing(point.extra_mass)
    body = Body(; name="wing", pos_ENU=[0, 0, 100])
    @test body.Q_KA2ENU == [1, 0, 0, 0]
    @test isnothing(body.extra_inertia_KA)
    @test Wing(; name="wing", pos_ENU=[0, 0, 100]).Q_KA2ENU == [1, 0, 0, 0]
    @test Tube(; name="le", bodies=("a", "b")) isa Tube{NoModel}
    @test_throws ArgumentError Point(; name="kite")
end

@testset "a table whose headers leave the schema's order is refused" begin
    document = fixture_document()
    headers = document["points"]["headers"]
    headers[2], headers[3] = headers[3], headers[2]
    @test_throws ArgumentError read_document(document)
end

@testset "a table whose units are not the schema's is refused" begin
    document = fixture_document()
    document["segments"]["units"][3] = "mm"
    @test_throws ArgumentError read_document(document)
    delete!(document["segments"], "units")
    @test_throws ArgumentError read_document(document)
end

"""A point model naming a point, and two groups of weighted points."""
mutable struct Anchored <: AbstractModel
    anchor::Any
    ref_points::Any
end
KiteGeometry.model_references(::Type{Anchored}) =
    (anchor=:points, ref_points=(WeightedRefs(:points), WeightedRefs(:points)))

"""The V3 system document with `change!` applied to its tether named `tether`."""
function changed_system(change!, tether="tether")
    system = v3_system_document()
    change!(only(filter(row -> row["name"] == tether, system["components"]["tethers"])))
    return system
end

@testset "a tether that disagrees with the system's is refused" begin
    document = fixture_document()
    @test_throws "tether tether is not in the system" SystemDefinition(
        document, changed_system(row -> row["name"] = "main"))
    @test_throws "names material bridle_line, the system says te_1" SystemDefinition(
        document, changed_system(row -> row["structure"]["material"] = "te_1"))
    @test_throws "the system says 0.005 m" SystemDefinition(
        document, changed_system(row -> row["structure"]["diameter"] = 0.005))
    @test_throws "the system says 251.0 m" SystemDefinition(
        document, changed_system(row -> row["structure"]["length"] = 251.0))
    system = v3_system_document()
    filter!(material -> material["name"] != "bridle_line", system["materials"])
    @test_throws "no materials named bridle_line" SystemDefinition(document, system)
end

"""The vendored V3 pair copied into a fresh directory, as structure and system paths."""
function copied_pair()
    directory = mktempdir()
    cp(joinpath(@__DIR__, "data", "structure"), joinpath(directory, "structure"))
    cp(joinpath(@__DIR__, "data", "system_config"), joinpath(directory, "system_config"))
    return (joinpath(directory, "structure", basename(FIXTURE)),
            joinpath(directory, "system_config", basename(V3_SYSTEM)))
end

@testset "a structure is read only with the system file it holds the hash of" begin
    structure, system = copied_pair()
    with_v3_models(() -> load_structure(structure), (:tubes,))
    open(io -> println(io, "# edited"), system, "a")
    @test_throws "hashes to $(system_sha(system))" with_v3_models(
        () -> load_structure(structure), (:tubes,))
end

@testset "saved structures read back with the system file written beside them" begin
    structure, system = copied_pair()
    with_v3_models((:tubes,)) do
        beam = load_structure(structure)
        psm = load_structure(joinpath(dirname(structure), basename(FIXTURES[2])))
        directory = mktempdir()
        paths = joinpath.(directory, ("beam.yml", "psm.yml"))
        save_structures(joinpath(directory, "system.yml"), paths[1] => beam,
                        paths[2] => psm; name="v3_kite")
        @test beam.metadata.system == "system.yml"
        @test beam.metadata.system_sha == system_sha(joinpath(directory, "system.yml"))
        @test structure_document(load_structure(paths[1])) == structure_document(beam)
        @test load_structure(paths[2]).system_tethers == beam.system_tethers
    end
end

@testset "a tool's reference columns are names in a document, indices in a definition" begin
    unregister_v3_models!((:points,))
    register_model!(:points, "anchored", Anchored, ("-", "-"); default=true)
    try
        model = Anchored(1, [2, [Any[1, 0.25], Any["kite", 0.75]]])
        system = small_system()
        system.points[1] = Point(; name="anchor", fixed=true, pos_ENU=[0, 0, 0],
                                 model=Anchored(nothing, nothing))
        system.points[2] = Point(; name="kite", pos_ENU=[0, 0, 100], model)
        held = SystemDefinition(; metadata=system.metadata, points=system.points,
                                segments=system.segments)
        @test held.points[2].model.ref_points == [2, [Any[1, 0.25], Any[2, 0.75]]]
        table = structure_document(held)["points"]
        @test table["data"][1][end - 1:end] == [nothing, nothing]
        @test table["data"][2][end - 1:end] ==
              ["anchor", ["kite", [["anchor", 0.25], ["kite", 0.75]]]]
        read_back = yaml_round_trip(held).points
        @test (read_back[1].anchor, read_back[1].ref_points) == (nothing, nothing)
        @test (read_back[2].anchor, read_back[2].ref_points) ==
              (1, [2, [[1, 0.25], [2, 0.75]]])
        refused(model) = SystemDefinition(;
            metadata=system.metadata, segments=system.segments,
            points=[system.points[1], Point(; name="kite", pos_ENU=[0, 0, 100], model)])
        @test_throws ArgumentError("points row kite, column anchor: no points at index 7"
                                   ) refused(Anchored(7, nothing))
        @test_throws ArgumentError("points row kite, column ref_points: no points named " *
                                   "ground") refused(Anchored(1, [2, ["ground"]]))
        model.ref_points = [1]
        @test_throws "points row kite, column ref_points: [1] must hold 2 references" (
            refused(model))
    finally
        unregister_model!(:points, "anchored")
        register_v3_models!((:points,))
    end
end

unregister_v3_models!(STAND_IN_BLOCKS)
