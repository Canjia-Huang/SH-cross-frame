# SH-cross-frame

[![Build and test](https://github.com/Canjia-Huang/SH-cross-frame/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/Canjia-Huang/SH-cross-frame/actions/workflows/ci.yml)

Compute a boundary-aligned 3D cross-frame field on a tetrahedral mesh or a closed surface. This CLI uses [Geolio](https://github.com/Canjia-Huang/geolio) for spherical harmonics (SH) solvers and FRA export, and Geogram for mesh I/O and tetrahedralization.

**Migrating from the standalone version?** The [original-author branch](https://github.com/Canjia-Huang/SH-cross-frame/tree/original-author) preserves the implementation from `5999bd7`, based on Kenshi Takayama's unofficial code. It writes one frame per **vertex**. On `main`, all methods write one frame per **tetrahedron**. Use the matching mesh's cell order when loading the result.

![Illustration from the archived implementation](.assets/teaser-figure.png)

## Build and test

Use CMake 3.30+, a C++20 compiler, Eigen, and a [Geogram](https://github.com/BrunoLevy/geogram) checkout built with tetrahedralization support. Follow [Geolio's build instructions](https://github.com/Canjia-Huang/geolio#readme) for platform dependencies and Geogram. Set `GEOGRAM_DIR` to the Geogram source root.

From this repository, with Geogram already built, run the following commands. Skip the clone if you already have a current Geolio checkout with its submodules.

```sh
git clone --recursive https://github.com/Canjia-Huang/geolio.git ../geolio
export GEOGRAM_DIR=/path/to/geogram
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
./build/bin/SHCrossFrame_CLI --help
```

CMake defaults to `../geolio`. Pass `-DGEOLIO_DIR=/path/to/geolio` to use another checkout. The CLI links to `Geolio::geolio`. The [manual CI workflow](.github/workflows/ci.yml) pins Geolio `a6efb3b` and Geogram `3ab7150`. For multi-configuration generators, select Release with `--config Release` when building and `-C Release` when testing. The executable is then in `build/bin/Release`.

## Examples

Run the default solver on two tetrahedra, then try the other methods.

```sh
./build/bin/SHCrossFrame_CLI -i data/bipyramid.mesh -o build/face.fra -v
./build/bin/SHCrossFrame_CLI -i data/s07u_notch.mesh --method cell -m 3 -o build/notch.fra
./build/bin/SHCrossFrame_CLI -i data/bipyramid.mesh --method algohex --dihedral-angle 60 -o build/aha.fra
```

For a closed surface, Geogram triangulates polygons as needed and fills the interior with tetrahedra. This quick example limits optimization to three iterations. Omit `-m 3` for the full iteration budget.

```sh
./build/bin/SHCrossFrame_CLI -i data/sculpture.obj -o build/sculpture.fra -m 3 -v
```

Keep `build/sculpture_tet.mesh` alongside `build/sculpture.fra`. Open `build/sculpture_fra_vis.geogram` in Vorpaview to see an oriented cube at each cell center. Opposite cube faces share the same `frame_axis` attribute.

## Options

| Option | Meaning |
| --- | --- |
| `-i, --in-mesh` | Required. Consistently oriented tetrahedra or a closed polygon surface. |
| `-o, --out-fra` | Output path, defaulting to `<input stem>.fra` in the working directory. |
| `--method` | `face` (default), `cell`, or `algohex`. |
| `-m, --max-iterations` | Default 1000 for face/cell and 500 for AlgoHex. Zero returns the projected initialization. |
| `--initial-weight` | Positive initialization weight for face/cell, default 0.01. |
| `-w, --alignment-weight` | Nonnegative boundary weight for face/cell, default 1000. |
| `--penalty` | Positive AlgoHex constraint penalty, default 100. |
| `--dihedral-angle` | AlgoHex sharp edge threshold in degrees, from 0 to 180, default 70. |
| `-v, --visualize` | Write `<output stem>_fra_vis.geogram` next to the FRA file. |

## FRA layout

Geolio writes the following header, where N is the tetrahedron count, followed by N rows of three XYZ axes each.

```text
FRA 1
N 3 4
ux uy uz vx vy vz wx wy wz
...
```

Axis signs and permutations can differ between equivalent frames. The values are frame vectors, not SH coefficients.

## Methods and references

- **face** uses shared face unknowns following Jin Huang, Yiying Tong, Hongyu Wei and Hujun Bao, [Boundary Aligned Smooth 3D Cross-Frame Field](https://doi.org/10.1145/2024156.2024177), ACM TOG 30(6), 2011. Geolio projects the mean of each tetrahedron's four face values.
- **cell** adapts the per-tetrahedron discretization of Jiong Chen's [3D Cross Field Generation](http://www.cad.zju.edu.cn/home/hj/11/SH-cross-frame-1607-JiongCHEN.7z) (2017).
- **algohex** adapts [AlgoHex](https://github.com/cgg-bern/AlgoHex)'s vertex-based initialization and projects the average vertex harmonics in each cell. See Ray, Sokolov and Lévy, [Practical 3D Frame Field Generation](https://doi.org/10.1145/2980179.2982408), 2016. This mode omits subsequent meshability repair.
