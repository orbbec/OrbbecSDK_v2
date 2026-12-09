// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "StereoLibrary.hpp"
#include "StereoModel.hpp"
#include "StereoPlatform.hpp"
#include "StereoTypes.hpp"

#include <memory>
#include <mutex>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------
// StereoManager: the single boundary between the SDK and the stereo
// algorithm.
//
// Responsibilities:
//   * detect the platform the process runs on (NVIDIA Orin, JetPack release)
//   * locate the matching algorithm package inside the stereo library root
//   * load the package with dlopen() and resolve its C ABI table
//   * hand out algorithm models and the resource locations the algorithm uses
//
// Nothing above this class knows how the algorithm is packaged or loaded: the
// filter asks the manager for a model and receives an ordinary C++ object.
//
// The algorithm packages are laid out as
//
//   <stereolib root>/<platform key>/lib/libstereo_model.so
//   <stereolib root>/<platform key>/lib/models/*.model
//
// with the platform key naming the JetPack release the package was built
// for, e.g. "nvidia_jetpack6.2" or "nvidia_jetpack7.2". The algorithm
// resolves its own models relative to the library directory and loads its
// runtime plugins and its license key from there as well.
// ---------------------------------------------------------------------------

namespace libobsensor {

class StereoManager {
public:
    // The manager is a process wide singleton: the algorithm library is
    // opened once and stays resident.
    static StereoManager &instance();

    // Loads the algorithm package that matches the running platform.
    // Idempotent: the package is opened once, and a failed attempt is
    // remembered so the failure is not repeated on every frame.
    bool ensureLoaded();

    // Discards a previous attempt and loads the package again.
    bool reload();

    bool isLoaded() const;

    // The detected platform. Valid once ensureLoaded() has run.
    stereo::StereoPlatformInfo platform() const;

    // The ABI table of the loaded package, or nullptr.
    const StereoDynamicApiV1 *api() const;

    // Directory that holds the loaded package, e.g.
    // "<root>/nvidia_jetpack7.2".
    const std::string &packageDirectory() const { return packageDirectory_; }

    // Directory that holds the algorithm library, e.g.
    // "<root>/nvidia_jetpack7.2/lib".
    const std::string &libraryDirectory() const { return libraryDirectory_; }

    // Directory that holds the algorithm models, e.g.
    // "<root>/nvidia_jetpack7.2/lib/models".
    const std::string &modelDirectory() const { return modelDirectory_; }

    // Full path of a bundled model file, e.g.
    // "<root>/nvidia_jetpack7.2/lib/models/model_medium.model". Returns the bare
    // file name when the algorithm is not loaded.
    std::string modelFilePath(const std::string &fileName) const;

    // Root that holds the packages of the loaded package.
    const std::string &rootDirectory() const { return rootDirectory_; }

    // Number of algorithm models that are currently in use.
    std::size_t liveModelCount() const;

    // Creates a model bound to the loaded algorithm.
    // Throws when the algorithm is not available.
    std::shared_ptr<stereo::StereoModel> createModel() const;

    // Reads a stereo calibration from a JSON file. Returns false when the
    // file cannot be read or does not describe a usable calibration.
    bool loadCalibrationJson(const std::string &path, stereo::StereoCalibration &calibration) const;

    // One line summary of the loaded package, for the log.
    std::string describe() const;

    // Directories that may hold the per-platform packages, resolved from the
    // environment and from the layout around the running binaries. Every
    // entry is tried, so an empty directory does not hide a populated one.
    static std::vector<std::string> resolveLibraryRootDirectories();

private:
    StereoManager() = default;

    // Opens one candidate package. Returns false and fills error() when the
    // package is missing or cannot be loaded on this platform. missing() is
    // set when the directory holds no algorithm at all.
    bool tryOpenPackage(const std::string &packageDirectory, std::string &error, bool &missing, std::string &foundRoot);

    // describe() without taking the lock. Used by the callers that already
    // hold it.
    std::string describeLocked() const;

    // Ordered list of the package directories to try.
    std::vector<std::string> collectPackageCandidates() const;

    mutable std::mutex      mutex_;
    bool                     loaded_{false};
    bool                     attempted_{false};
    // Models that were handed out and not destroyed yet. A reload is
    // refused while they exist: the algorithm package may not be closed
    // while a model of it is still in use.
    mutable std::size_t      liveModels_{0};
    stereo::StereoPlatformInfo platform_;
    stereo::StereoLibrary      library_;
    // Every directory that may hold the packages. All of them are searched,
    // so an empty directory does not hide a populated one.
    std::vector<std::string>   rootDirectories_;
    std::string         rootDirectory_;
    std::string         packageDirectory_;
    std::string         libraryDirectory_;
    std::string         modelDirectory_;
    std::string         failureReason_;
};

}  // namespace libobsensor
