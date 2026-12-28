# Headers
set(mvsData_files_headers
    geometry.hpp
    geometryTriTri.hpp
    OrientedPoint.hpp
    Pixel.hpp
    ROI.hpp
    Stat3d.hpp
    StaticVector.hpp
    structures.hpp
    Universe.hpp
    Voxel.hpp
)

# Sources
set(mvsData_files_sources
    geometry.cpp
    geometryTriTri.cpp
    Stat3d.cpp
    StaticVector.cpp
    structures.cpp
    Universe.cpp
)

alicevision_add_library(aliceVision_mvsData
    SOURCES ${mvsData_files_headers} ${mvsData_files_sources}
    PUBLIC_LINKS
        aliceVision_system
        aliceVision_numeric
        ZLIB::ZLIB
        Boost::boost
)

# Unit tests
alicevision_add_test(geometry_test.cpp
    NAME "mvsData_geometry"
    LINKS aliceVision_mvsData
)
