# Headers
set(cameraInit_files_headers
    Resolved.hpp
    Resolver.hpp
    IntrinsicBuilder.hpp
    GroupingKey.hpp
    IntrinsicPipeline.hpp
    PipelineFactory.hpp
    Report.hpp
    IntrinsicInitializer.hpp
    initializeSfMData.hpp
    sensor/SensorOrigin.hpp
    sensor/SensorSize.hpp
    sensor/SensorSources.hpp
    focal/FocalOrigin.hpp
    focal/FocalSources.hpp
    lens/LensOrigin.hpp
    lens/LensSources.hpp
    model/ModelChoice.hpp
    model/ModelOrigin.hpp
    model/ModelSources.hpp
    distortion/DistortionOrigin.hpp
    distortion/DistortionSources.hpp
    serial/SerialOrigin.hpp
    serial/SerialSources.hpp
)

# Sources
set(cameraInit_files_sources
    IntrinsicBuilder.cpp
    GroupingKey.cpp
    IntrinsicPipeline.cpp
    PipelineFactory.cpp
    Report.cpp
    IntrinsicInitializer.cpp
    initializeSfMData.cpp
    sensor/SensorSources.cpp
    focal/FocalSources.cpp
    lens/LensSources.cpp
    model/ModelSources.cpp
    distortion/DistortionSources.cpp
    serial/SerialSources.cpp
)

alicevision_add_library(aliceVision_cameraInitPipeline
    SOURCES ${cameraInit_files_headers} ${cameraInit_files_sources}
    PUBLIC_LINKS
        aliceVision_sfmData
        aliceVision_camera
        aliceVision_sensorDB
        aliceVision_lensCorrectionProfile
        aliceVision_image
    PRIVATE_LINKS
        aliceVision_system
        aliceVision_sfmDataIO
        Boost::boost
)

# Unit tests
alicevision_add_test(resolver_test.cpp NAME "cameraInit_resolver" LINKS aliceVision_cameraInitPipeline)
alicevision_add_test(sensor/sensor_test.cpp NAME "cameraInit_sensor" LINKS aliceVision_cameraInitPipeline)
alicevision_add_test(focal/focal_test.cpp NAME "cameraInit_focal" LINKS aliceVision_cameraInitPipeline)
alicevision_add_test(lens/lens_test.cpp NAME "cameraInit_lens" LINKS aliceVision_cameraInitPipeline)
alicevision_add_test(model/model_test.cpp NAME "cameraInit_model" LINKS aliceVision_cameraInitPipeline)
alicevision_add_test(distortion/distortion_test.cpp NAME "cameraInit_distortion" LINKS aliceVision_cameraInitPipeline)
alicevision_add_test(serial/serial_test.cpp NAME "cameraInit_serial" LINKS aliceVision_cameraInitPipeline)
alicevision_add_test(builder_test.cpp NAME "cameraInit_builder" LINKS aliceVision_cameraInitPipeline)
alicevision_add_test(pipeline_test.cpp NAME "cameraInit_pipeline" LINKS aliceVision_cameraInitPipeline)
alicevision_add_test(report_test.cpp NAME "cameraInit_report" LINKS aliceVision_cameraInitPipeline)
alicevision_add_test(initializer_test.cpp NAME "cameraInit_initializer" LINKS aliceVision_cameraInitPipeline)
