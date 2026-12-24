# ONNX models used by the photometric stereo pipelines (SphereDetection).
#
# Included from the top-level CMakeLists.txt when ALICEVISION_INSTALL_PHOTOMETRICSTEREO_MODELS is ON:
# defines the "photometricStereoModels" target (part of ALL) that downloads the models into the
# build directory, and installs them into share/aliceVision, where Meshroom looks for them.
#
# Also run in script mode by that target (cmake -P) to do the download itself:
#   -DMODEL_URL=<url> -DMODEL_SHA256=<hash> -DMODEL_OUTPUT=<file>

if(CMAKE_SCRIPT_MODE_FILE)
    # ── Script mode: download (skipped if the file is already there and valid) ──
    if(EXISTS "${MODEL_OUTPUT}")
        file(SHA256 "${MODEL_OUTPUT}" _existingHash)
        if(_existingHash STREQUAL MODEL_SHA256)
            return()
        endif()
        message(STATUS "Model hash mismatch, downloading it again: ${MODEL_OUTPUT}")
    endif()

    message(STATUS "Downloading the model: ${MODEL_URL}")
    # Download to a temporary name: an interrupted or corrupted download never leaves a file
    # that looks valid at the final path.
    set(_partial "${MODEL_OUTPUT}.part")
    # The hash is checked here rather than with EXPECTED_HASH, which raises its error
    # before the partial file can be removed.
    file(DOWNLOAD "${MODEL_URL}" "${_partial}"
         TLS_VERIFY ON
         STATUS _status)
    list(GET _status 0 _statusCode)
    if(NOT _statusCode EQUAL 0)
        file(REMOVE "${_partial}")
        list(GET _status 1 _statusMessage)
        message(FATAL_ERROR "Failed to download the model from ${MODEL_URL}: ${_statusMessage}")
    endif()
    file(SHA256 "${_partial}" _downloadedHash)
    if(NOT _downloadedHash STREQUAL MODEL_SHA256)
        file(REMOVE "${_partial}")
        message(FATAL_ERROR "Model hash mismatch for ${MODEL_URL}:\n"
                            "  expected: ${MODEL_SHA256}\n"
                            "  actual:   ${_downloadedHash}")
    endif()
    file(RENAME "${_partial}" "${MODEL_OUTPUT}")
    return()
endif()

# ── Configure mode ──

# Sphere detection model, pinned commit of https://gitlab.com/alicevision/SphereDetectionModel
set(ALICEVISION_SPHERE_DETECTION_MODEL_URL
    "https://gitlab.com/alicevision/SphereDetectionModel/-/raw/f30e7b50cd4e9c33db5d1482e43f0fc64854fcce/sphereDetection_Mask-RCNN.onnx")
set(ALICEVISION_SPHERE_DETECTION_MODEL_SHA256 "a260fd264d54f1531f6c2a78f87ed2fc1b18b62d112a9f2bab16d6298bebc32f")

set(_modelsDir "${CMAKE_BINARY_DIR}/photometricStereoModels")
set(_sphereDetectionModelFile "${_modelsDir}/sphereDetection_Mask-RCNN.onnx")

# Download at build time (not configure time), so that reconfiguring never downloads.
add_custom_target(photometricStereoModels ALL
    COMMAND ${CMAKE_COMMAND} -E make_directory "${_modelsDir}"
    COMMAND ${CMAKE_COMMAND}
            -DMODEL_URL=${ALICEVISION_SPHERE_DETECTION_MODEL_URL}
            -DMODEL_SHA256=${ALICEVISION_SPHERE_DETECTION_MODEL_SHA256}
            -DMODEL_OUTPUT=${_sphereDetectionModelFile}
            -P "${CMAKE_CURRENT_LIST_FILE}"
    COMMENT "Checking the photometric stereo models (downloads ~176 MB the first time)"
    VERBATIM
)

install(FILES "${_sphereDetectionModelFile}"
    DESTINATION ${CMAKE_INSTALL_DATADIR}/aliceVision
)
