# Copyright (c) Orbbec Inc. All Rights Reserved.
# Licensed under the MIT License.

cmake_minimum_required(VERSION 3.10)

target_sources(
    ${OB_TARGET_DEVICE}
    PRIVATE  ${CMAKE_CURRENT_LIST_DIR}/P257GDevice.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GDevice.cpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GDeviceInfo.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GDeviceInfo.cpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GDepthStreamer.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GDepthStreamer.cpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GDepthBasedSensor.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GDepthBasedSensor.cpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GAlgParamManager.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GAlgParamManager.cpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GStereoAlgorithmManager.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GStereoAlgorithmManager.cpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GMetadataTypes.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GMetadataParser.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GFrameMetadataParserContainer.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GMetadataModifier.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GMetadataModifier.cpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GSensorStreamStrategy.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GSensorStreamStrategy.cpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GSharedColorStreamManager.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GSharedColorStreamManager.cpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GVirtualProfileRegistry.hpp
             ${CMAKE_CURRENT_LIST_DIR}/P257GVirtualProfileRegistry.cpp
        )
