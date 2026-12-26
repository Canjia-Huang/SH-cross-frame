#include <CLI/CLI.hpp>
#include <geogram/basic/command_line.h>
#include <geogram/basic/command_line_args.h>
#include <geogram/mesh/mesh_geometry.h>
#include <geogram/mesh/mesh_tetrahedralize.h>
#include <geolio/directional/algohex_sh_frame_field.h>
#include <geolio/directional/sh_frame_field.h>
#include <geolio/io/fra_io.h>
#include <geolio/io/io.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using GEO::index_t;

namespace {
struct Options {
    std::string input, output;
    std::string method = "face";
    int iterations = -1;
    double initial = 0.01, alignment = 1000, penalty = 100, angle = 70;
    bool visualize = false;
};

std::vector<double> solve(const GEO::Mesh& mesh, const Options& opts) {
    std::vector<double> frames;
    const auto compute = [&](auto& solver) {
        if (opts.iterations >= 0)
            solver.max_iterations = static_cast<index_t>(opts.iterations);
        frames.resize(solver.value_count());
        solver.compute_frames(frames.data());
    };
    if (opts.method == "algohex") {
        geolio::AlgoHexSHFrameField solver(mesh);
        solver.penalty = opts.penalty;
        solver.dihedral_angle = opts.angle;
        compute(solver);
    } else {
        using SH = geolio::SphericalHarmonicsFrameField;
        SH solver(mesh);
        solver.initial_weight = opts.initial;
        solver.alignment_weight = opts.alignment;
        if (opts.method == "cell") solver.discretization = SH::Discretization::CellBased;
        compute(solver);
    }
    if (!std::all_of(frames.begin(), frames.end(), [](double x) { return std::isfinite(x); }))
        throw std::runtime_error("Non-finite frame output");
    return frames;
}

void save_glyphs(const GEO::Mesh& mesh, const std::vector<double>& frames, const std::string& path) {
    GEO::Mesh cubes;
    cubes.vertices.create_vertices(8 * mesh.cells.nb());
    cubes.cells.create_hexes(mesh.cells.nb());
    GEO::Attribute<index_t> axis(cubes.cell_facets.attributes(), "frame_axis");
    for (const auto c : mesh.cells) {
        const auto center = GEO::Geom::mesh_tet_center(mesh, c);
        const double radius = 0.3 * std::cbrt(GEO::mesh_cell_volume(mesh, c));
        for (index_t corner = 0; corner < 8; ++corner) {
            auto point = center;
            for (index_t k = 0; k < 3; ++k) {
                const double* v = frames.data() + 9ull * c + 3 * k;
                point += ((corner & (1u << k)) ? radius : -radius) * GEO::vec3(v[0], v[1], v[2]);
            }
            cubes.vertices.point(8 * c + corner) = point;
            cubes.cells.set_vertex(c, corner, 8 * c + corner);
        }
        for (index_t face = 0; face < 6; ++face)
            axis[cubes.cells.facet(c, face)] = face / 2;
    }
    if (!GEO::mesh_save(cubes, path))
        throw std::runtime_error("Cannot save " + path);
}
}

int main(int argc, char** argv) {
    CLI::App app{"Compute a boundary-aligned SH frame per tetrahedron with Geolio"};
    argv = app.ensure_utf8(argv);
    Options opts;
    app.add_option("-i,--in-mesh", opts.input, "Tetrahedra or closed polygon surface")
        ->required()->check(CLI::ExistingFile);
    app.add_option("-o,--out-fra", opts.output, "Output FRA (default: <input stem>.fra)");
    app.add_option("--method", opts.method, "Geolio solver")->capture_default_str()
        ->check(CLI::IsMember({"face", "cell", "algohex"}));
    app.add_option("-m,--max-iterations", opts.iterations,
        "Iteration limit (face/cell: 1000, algohex: 500, 0: initialization only)")
        ->check(CLI::NonNegativeNumber);
    auto* initial = app.add_option("--initial-weight", opts.initial, "SH initialization weight")
        ->capture_default_str()->check(CLI::PositiveNumber);
    auto* alignment = app.add_option("-w,--alignment-weight", opts.alignment, "SH boundary weight")
        ->capture_default_str()->check(CLI::NonNegativeNumber);
    auto* penalty = app.add_option("--penalty", opts.penalty, "AlgoHex constraint penalty")
        ->capture_default_str()->check(CLI::PositiveNumber);
    auto* angle = app.add_option("--dihedral-angle", opts.angle, "AlgoHex sharp edge threshold in degrees")
        ->capture_default_str()->check(CLI::Range(0., 180.));
    app.add_flag("-v,--visualize", opts.visualize, "Save oriented cubes as <output stem>_fra_vis.geogram");
    CLI11_PARSE(app, argc, argv);

    try {
        if (opts.method == "algohex" ? initial->count() || alignment->count() : penalty->count() || angle->count())
            throw std::invalid_argument("Solver option does not apply to --method " + opts.method);
        if (opts.output.empty()) opts.output = fs::path(opts.input).stem().string() + ".fra";
        if (fs::path(opts.output).extension() != ".fra")
            throw std::invalid_argument("Expected a .fra output path");
        const auto base = fs::path(opts.output).replace_extension().string();
        const auto check_output = [&](const std::string& path) {
            if (fs::exists(path) && fs::equivalent(path, opts.input))
                throw std::invalid_argument("Output would overwrite input: " + path);
        };
        check_output(opts.output);
        if (opts.visualize) check_output(base + "_fra_vis.geogram");

        GEO::initialize(GEO::GEOGRAM_INSTALL_ALL);
        GEO::CmdLine::import_arg_group("standard");
        GEO::CmdLine::import_arg_group("algo");
        geolio::register_additional_MeshIOHandlers();
        GEO::Mesh mesh;
        if (!GEO::mesh_load(opts.input, mesh) || mesh.vertices.dimension() != 3)
            throw std::runtime_error("Cannot load a 3D mesh from " + opts.input);
        const bool surface = mesh.cells.nb() == 0;
        if (surface) {
            check_output(base + "_tet.mesh");
            if (!mesh.facets.nb())
                throw std::invalid_argument("Expected a closed polygon surface");
            GEO::MeshTetrahedralizeParameters params;
            if (!GEO::mesh_tetrahedralize(mesh, params) || !mesh.cells.nb())
                throw std::runtime_error("Tetrahedralization failed");
        }
        if (!mesh.cells.are_simplices())
            throw std::invalid_argument("Only tetrahedral volume cells are supported");
        mesh.cells.connect();
        const auto frames = solve(mesh, opts);
        if (surface && !GEO::mesh_save(mesh, base + "_tet.mesh"))
            throw std::runtime_error("Cannot save tetrahedral mesh");
        if (!geolio::fra_save(opts.output, 3, frames, true, true))
            throw std::runtime_error("Cannot save " + opts.output);
        if (opts.visualize) save_glyphs(mesh, frames, base + "_fra_vis.geogram");
        std::cout << "Saved " << mesh.cells.nb() << " cell frames to " << opts.output << '\n';
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
}
