# Copyright (c) Orbbec Inc. All Rights Reserved.
# Licensed under the MIT License.

cmake_minimum_required(VERSION 3.10)

target_sources(
    ${OB_TARGET_DEVICE}
    PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}/P157GMetadataModifier.hpp
        ${CMAKE_CURRENT_LIST_DIR}/P157GMetadataModifier.cpp
        ${CMAKE_CURRENT_LIST_DIR}/P157GMetadataParser.hpp
        ${CMAKE_CURRENT_LIST_DIR}/P157GMetadataTypes.hpp
        ${CMAKE_CURRENT_LIST_DIR}/P157GFrameMetadataParserContainer.hpp
        ${CMAKE_CURRENT_LIST_DIR}/P157GDevice.hpp
        ${CMAKE_CURRENT_LIST_DIR}/P157GDevice.cpp
        ${CMAKE_CURRENT_LIST_DIR}/P157GAlgParamManager.hpp
        ${CMAKE_CURRENT_LIST_DIR}/P157GAlgParamManager.cpp
        ${CMAKE_CURRENT_LIST_DIR}/P157GDeviceInfo.hpp
        ${CMAKE_CURRENT_LIST_DIR}/P157GDeviceInfo.cpp
)
