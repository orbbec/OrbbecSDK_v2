# Copyright (c) Orbbec Inc. All Rights Reserved.
# Licensed under the MIT License.

cmake_minimum_required(VERSION 3.10)

add_library(algorithm STATIC)
file(GLOB_RECURSE SOURCE_FILES "stereo/*.cpp")
file(GLOB_RECURSE HEADERS_FILES "stereo/*.hpp" "stereo/*.h")
target_sources(algorithm PRIVATE ${SOURCE_FILES} ${HEADERS_FILES})

target_link_libraries(algorithm PUBLIC ob::shared PRIVATE ${CMAKE_DL_LIBS})
target_include_directories(algorithm PUBLIC
    ${OB_PUBLIC_HEADERS_DIR}
    ${CMAKE_CURRENT_LIST_DIR}
    "${OB_PROJECT_ROOT_DIR}/extensions/stereoalg/include")

add_library(ob::algorithm ALIAS algorithm)
ob_source_group(ob::algorithm)
set_target_properties(algorithm PROPERTIES FOLDER "modules")

set(OB_STEREO_MODEL_PACKAGES_DIR "${OB_PROJECT_ROOT_DIR}/extensions/stereoalg/platforms" CACHE PATH
    "Source directory of the stereo algorithm packages")
if(DEFINED OB_STEREO_MODEL_INSTALL_ROOT)
    set(_stereo_install_root "${OB_STEREO_MODEL_INSTALL_ROOT}")
elseif(DEFINED OBV_ROOT_DIR AND DEFINED OB_PACK_TOOL_INSTALL_DIR)
    set(_stereo_install_root "${OB_PACK_TOOL_INSTALL_DIR}/extensions/stereolib")
else()
    set(_stereo_install_root "lib/extensions/stereolib")
endif()

file(GLOB _stereo_package_dirs LIST_DIRECTORIES true "${OB_STEREO_MODEL_PACKAGES_DIR}/*")
foreach(_package_dir ${_stereo_package_dirs})
    if(NOT IS_DIRECTORY "${_package_dir}")
        continue()
    endif()

    get_filename_component(_package_key "${_package_dir}" NAME)
    file(GLOB _package_libraries "${_package_dir}/lib/libstereo_model.so.*")
    set(_has_versioned_library FALSE)
    foreach(_package_library ${_package_libraries})
        get_filename_component(_library_name "${_package_library}" NAME)
        if(_library_name MATCHES "^libstereo_model\\.so\\.[0-9]+\\.[0-9]+\\.[0-9]+$")
            set(_has_versioned_library TRUE)
            break()
        endif()
    endforeach()

    if(NOT _has_versioned_library)
        message(STATUS "StereoManager: no algorithm library in ${_package_key}; package skipped")
        continue()
    endif()

    if(NOT EXISTS "${_package_dir}/lib/libstereo_runtime_plugins.so")
        message(FATAL_ERROR "StereoManager: incomplete stereo algorithm package ${_package_key}")
    endif()
    file(GLOB_RECURSE _package_models "${_package_dir}/*.model")
    if(NOT _package_models)
        message(FATAL_ERROR "StereoManager: incomplete stereo algorithm models in ${_package_key}")
    endif()

    message(STATUS "StereoManager: package ${_package_key} -> ${_stereo_install_root}/${_package_key}")
    # The algorithm resolves models relative to the loaded library.
    install(DIRECTORY "${_package_dir}/" DESTINATION "${_stereo_install_root}/${_package_key}")
endforeach()

if(CMAKE_LIBRARY_OUTPUT_DIRECTORY)
    add_custom_target(stereo_algorithm_runtime_assets ALL
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/extensions/stereolib"
        COMMAND ${CMAKE_COMMAND} -E copy_directory
                "${OB_STEREO_MODEL_PACKAGES_DIR}"
                "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/extensions/stereolib"
        VERBATIM)
endif()

if(OB_IS_MAIN_PROJECT AND OB_INSTALL_EXAMPLES_SOURCE AND OB_BUILD_EXAMPLES)
    install(FILES "${OB_PROJECT_ROOT_DIR}/extensions/stereoalg/include/stereo_model.hpp"
            DESTINATION "examples/src/extensions/stereoalg/include")
endif()
