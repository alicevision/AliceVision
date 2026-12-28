# Headers
set(sfmDataIO_files_headers
    sfmDataIO.hpp
    bafIO.hpp
    colmap.hpp
    formatVersion.hpp
    gtIO.hpp
    jsonIO.hpp
    jsonMigration.hpp
    middlebury.hpp
    plyIO.hpp
    viewIO.hpp
    sceneSample.hpp
)

# Sources
set(sfmDataIO_files_sources
    sfmDataIO.cpp
    bafIO.cpp
    colmap.cpp
    gtIO.cpp
    jsonIO.cpp
    jsonMigration.cpp
    middlebury.cpp
    plyIO.cpp
    viewIO.cpp
    sceneSample.cpp
)

# SfMDataFeed relies on dataio, which is only built with the SfM part
if (ALICEVISION_BUILD_SFM)
    list(APPEND sfmDataIO_files_headers SfMDataFeed.hpp)
    list(APPEND sfmDataIO_files_sources SfMDataFeed.cpp)
endif()

if (ALICEVISION_HAVE_ALEMBIC)
    list(APPEND sfmDataIO_files_headers
        AlembicExporter.hpp
        AlembicImporter.hpp
        AlembicMigration.hpp
        ExternalAlembicImporter.hpp
    )
    list(APPEND sfmDataIO_files_sources
        AlembicExporter.cpp
        AlembicImporter.cpp
        AlembicMigration.cpp
        ExternalAlembicImporter.cpp
    )
endif()

if (ALICEVISION_HAVE_USD)

    list(APPEND sfmDataIO_files_headers
        UsdExporter.hpp
        usdIO.hpp
        usdMigration.hpp
    )
    list(APPEND sfmDataIO_files_sources
        UsdExporter.cpp
        usdIO.cpp
        usdMigration.cpp
    )
endif()

alicevision_add_library(aliceVision_sfmDataIO
    SOURCES ${sfmDataIO_files_headers} ${sfmDataIO_files_sources}
    PUBLIC_LINKS
        aliceVision_sfmData
        aliceVision_camera
    PRIVATE_LINKS
        assimp::assimp
        aliceVision_image
        aliceVision_system
        Boost::regex
        Boost::boost
)


if (ALICEVISION_BUILD_SFM)
    target_link_libraries(aliceVision_sfmDataIO
        PUBLIC aliceVision_dataio
    )
endif()

if (ALICEVISION_HAVE_ALEMBIC)
    target_link_libraries(aliceVision_sfmDataIO
        PRIVATE Alembic::Alembic
    )
    # There is a missing include dependency in Alembic cmake export.
    target_include_directories(aliceVision_sfmDataIO
        PRIVATE "${ILMBASE_INCLUDE_DIR}"
    )
endif()

if (ALICEVISION_HAVE_USD)
    target_link_libraries(aliceVision_sfmDataIO
        PUBLIC usd
               usdGeom
               gf
               tf
               vt
               sdf
    )
endif()

# Unit tests

alicevision_add_test(sfmDataIO_test.cpp
    NAME "sfmDataIO"
    LINKS aliceVision_sfmData
          aliceVision_sfmDataIO
          aliceVision_system
)

alicevision_add_test(sfmDataIOCompatibilityJson_test.cpp
    NAME "sfmDataIOCompatibilityJson"
    LINKS aliceVision_sfmData
          aliceVision_sfmDataIO
          aliceVision_system
)

alicevision_add_test(jsonMigration_test.cpp
    NAME "sfmDataIO_jsonMigration"
    LINKS aliceVision_sfmData
          aliceVision_sfmDataIO
          aliceVision_system
)

if (ALICEVISION_HAVE_USD)
    alicevision_add_test(usdMigration_test.cpp
        NAME "sfmDataIO_usdMigration"
        LINKS aliceVision_sfmData
              aliceVision_sfmDataIO
              aliceVision_system
    )
endif()

if (ALICEVISION_HAVE_ALEMBIC)
    alicevision_add_test(AlembicMigration_test.cpp
        NAME "sfmDataIO_alembicMigration"
        LINKS aliceVision_sfmDataIO
    )
    alicevision_add_test(sfmDataIOCompatibilityAbc_test.cpp
        NAME "sfmDataIOCompatibilityAbc"
        LINKS aliceVision_sfmData
              aliceVision_sfmDataIO
              aliceVision_system
    )
    alicevision_add_test(alembicIO_test.cpp
        NAME "sfmDataIO_alembic"
        LINKS aliceVision_sfmDataIO
    )
endif()


alicevision_add_test(middlebury_test.cpp
    NAME "sfmDataIO_middlebury"
    LINKS aliceVision_numeric
          aliceVision_sfmDataIO
)

alicevision_add_test(colmap_test.cpp
    NAME "sfmDataIO_colmap"
    LINKS aliceVision_numeric
          aliceVision_sfmDataIO
)


# SWIG Binding
if (ALICEVISION_BUILD_SWIG_BINDING)
    alicevision_swig_add_library(sfmDataIO
        SOURCES SfMDataIO.i
        PUBLIC_LINKS
            aliceVision_sfmDataIO
            ${Python3_LIBRARIES}
        PRIVATE_INCLUDE_DIRS
            ../include
            ${ALICEVISION_ROOT}/include
            ${Python3_INCLUDE_DIRS}
            ${Python3_NumPy_INCLUDE_DIRS}
    )
endif()
