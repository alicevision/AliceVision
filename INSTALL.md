# Building AliceVision

The libraries AliceVision depends on, with their minimum versions, are listed in [Dependencies](#dependencies).

Pick the section for your platform and follow the steps in order:

- [Windows](#windows), with the dependencies either:
  - [downloaded prebuilt](#option-a-download-the-prebuilt-dependencies-fastest), so only AliceVision itself is compiled, or
  - [built from scratch](#option-b-build-the-dependencies-from-scratch) with vcpkg.
- [Linux](#linux): builds all dependencies from scratch, then AliceVision, in a single CMake run.
- [Docker](#docker): builds a ready-to-use Linux image.
- macOS: see [INSTALL_macOS.md](INSTALL_macOS.md).

Once AliceVision is built, see [Using AliceVision with Meshroom](#using-alicevision-with-meshroom).


## Windows

### 1. Install the tools

- [Git](https://git-scm.com/download/win)
- [CMake](https://cmake.org/download/) >= 3.30
- [Visual Studio](https://visualstudio.microsoft.com/) with the **Desktop development with C++** workload
- [CUDA Toolkit](https://developer.nvidia.com/cuda-toolkit-archive) >= 11.0, and **13.5** if you use the prebuilt dependencies (see step 3). Install it *after* Visual Studio, so that it adds its Visual Studio integration.

Run all the commands below in the same **Command Prompt** (`cmd.exe`, not PowerShell). The guide uses `C:\dev` as the working folder: you can change it, as long as you change it in every command.

### 2. Get the sources

```bat
cd C:\dev
git clone --recursive https://github.com/alicevision/AliceVision.git
```

### 3. Get the dependencies

Choose **one** of the two options below. Both put the dependencies in `C:\dev\AliceVision_deps\x64-windows-release` and set `AV_DEPS`, which the next steps use.

#### Option A: download the prebuilt dependencies (fastest)

Requires CUDA **13.5**, the version the archive was built with.

```bat
mkdir C:\dev\AliceVision_deps
curl -L -o C:\dev\AliceVision_deps\deps.zip https://github.com/alicevision/vcpkg/releases/download/2026.11.25/x64-windows-release.zip
tar -xf C:\dev\AliceVision_deps\deps.zip -C C:\dev\AliceVision_deps
del C:\dev\AliceVision_deps\deps.zip

set AV_DEPS=C:\dev\AliceVision_deps\x64-windows-release
```

#### Option B: build the dependencies from scratch

Works with the CUDA version installed in step 1, and takes several hours. The dependencies are built with [our vcpkg fork](https://github.com/alicevision/vcpkg), from the list in AliceVision's `vcpkg.json`.

```bat
cd C:\dev
git clone https://github.com/alicevision/vcpkg --branch alicevision_master
cd vcpkg
bootstrap-vcpkg.bat

cd C:\dev\AliceVision
C:\dev\vcpkg\vcpkg.exe install --triplet=x64-windows-release --host-triplet=x64-windows-release
C:\dev\vcpkg\vcpkg.exe export --raw --output-dir=C:\dev\AliceVision_deps --output=x64-windows-release ^
    --triplet=x64-windows-release --host-triplet=x64-windows-release

set AV_DEPS=C:\dev\AliceVision_deps\x64-windows-release
```

`vcpkg install` must be run from the AliceVision folder, where `vcpkg.json` is.

#### Check

With either option, `C:\dev\AliceVision_deps\x64-windows-release\scripts\buildsystems\vcpkg.cmake` must exist after this step.

### 4. Create the Python environment

AliceVision's Python binding must be built with the Python shipped in the dependencies:

```bat
%AV_DEPS%\installed\x64-windows-release\tools\python3\python.exe -m venv C:\dev\AliceVision_venv
C:\dev\AliceVision_venv\Scripts\python.exe -m pip install -r C:\dev\AliceVision\requirements.txt
```

### 5. Configure

```bat
cd C:\dev\AliceVision
cmake -S . -B build -A x64 -T host=x64 ^
    -DCMAKE_TOOLCHAIN_FILE=%AV_DEPS%\scripts\buildsystems\vcpkg.cmake ^
    -DVCPKG_TARGET_TRIPLET=x64-windows-release ^
    -DVCPKG_MANIFEST_MODE=OFF ^
    -DCMAKE_BUILD_TYPE=Release ^
    -DCMAKE_INSTALL_PREFIX=C:\dev\AliceVision_install ^
    -DPython3_EXECUTABLE=C:\dev\AliceVision_venv\Scripts\python.exe ^
    -DBOOST_NO_CXX11=ON ^
    -DALICEVISION_USE_CUDA=ON ^
    -DALICEVISION_USE_OPENCV=ON ^
    -DALICEVISION_USE_CCTAG=ON ^
    -DALICEVISION_USE_POPSIFT=ON ^
    -DALICEVISION_USE_ALEMBIC=ON ^
    -DALICEVISION_BUILD_SWIG_BINDING=ON ^
    -DALICEVISION_INSTALL_SENSORDB=ON
```

### 6. Build, install and bundle

```bat
cmake --build build --config Release --target install --parallel
cmake --build build --config Release --target bundle
```

The bundle, in `C:\dev\AliceVision_install\bundle`, is a self-contained copy of AliceVision with all the DLLs and the Python runtime it needs. This is the folder to use.

You can also open `build\aliceVision.sln` in Visual Studio and build the `INSTALL` then `bundle` targets in the `Release` configuration.

### 7. Set the environment and check

```bat
setx ALICEVISION_ROOT C:\dev\AliceVision_install\bundle
```

Open a new Command Prompt, then:

```bat
%ALICEVISION_ROOT%\bin\aliceVision_cameraInit.exe --help
```


## Linux

This builds every dependency from source, then AliceVision. Expect it to take a few hours the first time.

### 1. Install the tools

- GCC >= 12 (with `g++` and `gfortran`)
- CUDA Toolkit >= 11 (the Docker images use 12.8). To build without CUDA, add `-DAV_USE_CUDA=OFF` in step 4.
- Python 3 with `venv` (preferably the same version as the Meshroom you will use, e.g. 3.11)
- The build tools below:

Ubuntu:
```bash
sudo apt-get install build-essential gcc-12 g++-12 gfortran-12 git curl unzip zstd pkg-config \
    automake autoconf bison libtool nasm yasm texinfo libssl-dev libpcre2-dev python3-venv
export CC=gcc-12 CXX=g++-12 FC=gfortran-12
```

Rocky Linux / RHEL 9:
```bash
sudo dnf install epel-release dnf-plugins-core
sudo dnf config-manager --set-enabled crb
sudo dnf install gcc-toolset-12-gcc-c++ gcc-toolset-12-gcc-gfortran git wget unzip zstd \
    automake autoconf bison libtool nasm yasm texinfo openssl-devel pcre2-devel which file diffutils
source /opt/rh/gcc-toolset-12/enable
```

### 2. Get the sources and create the Python environment

```bash
cd ~/dev
git clone --recursive https://github.com/alicevision/AliceVision.git

python3 -m venv ~/dev/AliceVision_venv
source ~/dev/AliceVision_venv/bin/activate
pip install -r AliceVision/requirements.txt "cmake>=3.30,<4"
```

The venv provides NumPy for the Python binding and a CMake version that all the dependencies support. Keep it activated for the next steps.

### 3. Configure

```bash
mkdir ~/dev/build && cd ~/dev/build
cmake ../AliceVision \
    -DCMAKE_BUILD_TYPE=Release \
    -DALICEVISION_BUILD_DEPENDENCIES=ON \
    -DAV_BUILD_DEPENDENCIES_PARALLEL=0 \
    -DCMAKE_INSTALL_PREFIX=$HOME/dev/AliceVision_install \
    -DALICEVISION_INSTALL_SENSORDB=ON
```

`AV_BUILD_DEPENDENCIES_PARALLEL=0` compiles each dependency with all CPU cores. If the build runs out of memory, set it to a lower number instead.

### 4. Build and install

```bash
cmake --build .
cmake --install .
```

Everything is installed in `~/dev/AliceVision_install`.

### 5. Set the environment and check

Add these lines to your `~/.bashrc`:

```bash
export ALICEVISION_ROOT=$HOME/dev/AliceVision_install
export PATH=$ALICEVISION_ROOT/bin:$PATH
export LD_LIBRARY_PATH=$ALICEVISION_ROOT/lib:$ALICEVISION_ROOT/lib64:$LD_LIBRARY_PATH
export PYTHONPATH=$ALICEVISION_ROOT/lib/python:$ALICEVISION_ROOT/lib64/python:$PYTHONPATH
```

Open a new terminal, then:

```bash
aliceVision_cameraInit --help
```


## Docker

Requirements: Docker (with BuildKit) or Podman, and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) to run the image.

### 1. Build the images

From the root of the AliceVision repository:

```bash
./docker/build-rocky.sh      # Rocky Linux 9, CUDA 12.8
# or
./docker/build-ubuntu.sh     # Ubuntu 22.04, CUDA 12.8
```

This builds a dependencies image, then the AliceVision image on top of it. The versions can be changed with environment variables, for example:

```bash
AV_VERSION=3.4.0 CUDA_VERSION=12.8.0 ROCKY_VERSION=9 ./docker/build-rocky.sh
```

builds `alicevision/alicevision:3.4.0-rocky9-cuda12.8.0`. See [docker/build-image.sh](docker/build-image.sh) for all the variables.

### 2. Run

```bash
docker run -it --runtime=nvidia alicevision/alicevision:3.4.0-rocky9-cuda12.8.0
```

AliceVision is ready to use in the container: `ALICEVISION_ROOT` points to `/opt/AliceVision_bundle`, whose `bin` folder is in the `PATH`.

To use the optional [runtime assets](#optional-runtime-assets), download them into a local folder and mount it:

```bash
docker run -it --runtime=nvidia \
    -v "$(pwd)/assets:/opt/AliceVision_assets:ro" \
    -e ALICEVISION_VOCTREE=/opt/AliceVision_assets/vlfeat_K80L3.SIFT.tree \
    alicevision/alicevision:3.4.0-rocky9-cuda12.8.0
```

To copy the build out of the image:

```bash
CID=$(docker create alicevision/alicevision:3.4.0-rocky9-cuda12.8.0)
docker cp ${CID}:/opt/AliceVision_bundle .
docker rm ${CID}
```


## Using AliceVision with Meshroom

[Meshroom](https://github.com/alicevision/Meshroom) finds AliceVision's nodes and pipelines with these variables, which use the `ALICEVISION_ROOT` set above:

Windows:
```bat
setx MESHROOM_NODES_PATH %ALICEVISION_ROOT%\share\meshroom
setx MESHROOM_PIPELINE_TEMPLATES_PATH %ALICEVISION_ROOT%\share\meshroom
```

Linux:
```bash
export MESHROOM_NODES_PATH=$ALICEVISION_ROOT/share/meshroom:$MESHROOM_NODES_PATH
export MESHROOM_PIPELINE_TEMPLATES_PATH=$ALICEVISION_ROOT/share/meshroom:$MESHROOM_PIPELINE_TEMPLATES_PATH
```

The camera sensor database is installed in `$ALICEVISION_ROOT/share/aliceVision` by the steps above and found automatically.

### Optional runtime assets

Some nodes need extra files. Download the ones you need and point the matching variable to them:

| Asset | Used for | Variable | Download |
| --- | --- | --- | --- |
| Vocabulary tree | Image matching on large datasets (> 200 images) | `ALICEVISION_VOCTREE` | [vlfeat_K80L3.SIFT.tree](https://gitlab.com/alicevision/trainedVocabularyTreeData/raw/master/vlfeat_K80L3.SIFT.tree) |
| Sphere detection model | Sphere detection (photometric stereo) | `ALICEVISION_SPHERE_DETECTION_MODEL` | [sphereDetection_Mask-RCNN.onnx](https://gitlab.com/alicevision/SphereDetectionModel/-/raw/main/sphereDetection_Mask-RCNN.onnx) |
| Color chart detection model | Color chart detection | `ALICEVISION_COLORCHARTDETECTION_MODEL_FOLDER` | [ColorchartDetectionModel](https://gitlab.com/alicevision/ColorchartDetectionModel) (`git clone` the repository) |

If a variable is not set, the file is looked for in `$ALICEVISION_ROOT/share/aliceVision`. The vocabulary tree and the sphere detection model can also be downloaded and installed there at build time with `-DALICEVISION_INSTALL_VOCTREE=ON` and `-DALICEVISION_INSTALL_PHOTOMETRICSTEREO_MODELS=ON`.


## Dependencies

AliceVision depends on external libraries:

* [Assimp >= 5.0.0](https://github.com/assimp/assimp)
* [Boost >= 1.74.0](https://www.boost.org)
* [Ceres >= 1.10.0](https://github.com/ceres-solver/ceres-solver)
* CoinUtils >= 2.9.3; use [our fork](https://github.com/alicevision/CoinUtils) with a CMake build system
* Coin-or linear programming (Clp); use [our fork](https://github.com/alicevision/Clp) with a CMake build system
* [Eigen >= 3.3.4](https://gitlab.com/libeigen/eigen)
* [Expat >= 2.4.8](https://libexpat.github.io/)
* Flann >= 1.8.4; use [our fork](https://github.com/alicevision/flann) with a CMake build system
* [Geogram >= 1.7.5 (recommended >= 1.8.8)](https://github.com/BrunoLevy/geogram)
* [nanoflann >= 1.5.4](https://github.com/jlblancoc/nanoflann)
* [OpenEXR >= 2.5](https://github.com/AcademySoftwareFoundation/openexr)
* [OpenImageIO >= 3.0.0](https://github.com/OpenImageIO/oiio)
* [OpenMesh >= 9.0](https://www.graphics.rwth-aachen.de/software/openmesh/)
* Open Solver Interface (Osi) >= 0.106.10; use [our fork](https://github.com/alicevision/Osi) with a CMake build system
* [zlib](https://www.zlib.net)

Other optional libraries can enable specific features (check [Common CMake options](#common-cmake-options) for enabling them):

* Alembic (data I/O)
* CCTag (feature extraction/matching and localization on CPU or GPU)
* Cuda >= 11.0 (feature extraction and depth map computation)
* Embree >= 4 (ray tracing)
* Magma (required for UncertaintyTE)
* Mosek >= 6 (linear programming)
* OpenCV >= 3.4.11 (feature extraction, calibration module, video IO), >= 4.5 for colorchecker (mcc)
* OpenMP (enable multi-threading)
* PCL (Point Cloud Library) >= 1.12.1 for the registration module
* PopSift (feature extraction on GPU)
* UncertaintyTE (Uncertainty computation)
* Lemon >= 1.3
* libe57format (support reading .e57 files)
* SWIG, Python 3 and NumPy 1.26 (Python binding for AliceVision modules)

AliceVision also depends on some embedded libraries:

* MeshSDFilter (internal)


## Common CMake options

Add them to the configure command as `-D<OPTION>=<VALUE>`.

| Option | Default | Description |
| --- | --- | --- |
| `ALICEVISION_USE_CUDA` | `ON` | CUDA support (feature extraction, depth maps). With `ALICEVISION_BUILD_DEPENDENCIES=ON`, use `AV_USE_CUDA` instead. |
| `ALICEVISION_USE_OPENCV` | `OFF` | OpenCV-based features (calibration, color charts, video input) |
| `ALICEVISION_USE_POPSIFT` | `AUTO` | GPU SIFT feature extraction |
| `ALICEVISION_USE_CCTAG` | `AUTO` | CCTag markers |
| `ALICEVISION_USE_APRILTAG` | `AUTO` | AprilTag markers |
| `ALICEVISION_USE_ALEMBIC` | `AUTO` | Alembic import/export |
| `ALICEVISION_USE_ONNX_GPU` | `ON` | Run ONNX models with CUDA; set to `OFF` if it causes errors |
| `ALICEVISION_BUILD_SWIG_BINDING` | `OFF` | Python binding (needs Python 3 and NumPy 1.26) |
| `ALICEVISION_BUILD_TESTS` | `OFF` | Unit tests, run with `ctest --test-dir build -C Release` |
| `ALICEVISION_INSTALL_SENSORDB` | `OFF` | Download and install the camera sensor database |
| `ALICEVISION_INSTALL_VOCTREE` | `OFF` | Download and install the vocabulary tree (~266 MB) |
| `ALICEVISION_INSTALL_PHOTOMETRICSTEREO_MODELS` | `OFF` | Download and install the photometric stereo ONNX models (sphere detection, ~176 MB) |
| `ALICEVISION_INSTALL_MESHROOM_PLUGIN` | `ON` | Install the Meshroom nodes and pipelines |

`AUTO` enables the feature when its dependency is found. Set it to `ON` to make the configure step fail if it is not.

To build with dependencies you already have installed, pass their install folders with `-DCMAKE_PREFIX_PATH="/path/to/deps1;/path/to/deps2"`. See [Dependencies](#dependencies) for the list of libraries and their minimum versions.


## Using AliceVision as a library

Once AliceVision is installed, link to its modules from your own CMake project:

```cmake
find_package(AliceVision CONFIG REQUIRED)
add_executable(main main.cpp)
target_link_libraries(main PUBLIC aliceVision_sfmDataIO)
```

Configure your project with `-DCMAKE_PREFIX_PATH=/path/to/AliceVision_install`. See [src/software/utils/aliceVisionAs3rdParty](src/software/utils/aliceVisionAs3rdParty) for a complete example.
