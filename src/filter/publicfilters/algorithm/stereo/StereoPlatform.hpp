// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include <string>
#include <vector>

// ---------------------------------------------------------------------------
// Runtime platform detection for the stereo algorithm packages.
//
// The algorithm packages are built against a specific CUDA/TensorRT stack, so
// a device may only load the package that matches its JetPack release. This
// module answers the question "which package belongs on this machine?" from
// the information the OS already exposes:
//
//   * /etc/nv_tegra_release  -> L4T release (JetPack family)
//   * /usr/local/cuda/...    -> CUDA runtime version
//   * /proc/device-tree/model -> board model (Orin, Xavier, ...)
//
// The platform key doubles as the directory name of the package inside the
// stereo library root, e.g. "nvidia_jetpack7.2".
// ---------------------------------------------------------------------------

namespace libobsensor {
namespace stereo {

// A stereo algorithm package known to the SDK.
//
// The key is the directory name of the package inside the stereo library
// root. cudaMajor selects the package on a CUDA runtime; l4tMajorMin /
// l4tMajorMax select it when only the L4T release is known.
struct StereoPlatformDescriptor {
    const char *key;
    const char *displayName;
    int         cudaMajor;
    int         l4tMajorMin;
    int         l4tMajorMax;
};

struct StereoPlatformInfo {
    bool        detected{false};
    std::string vendor;         // "nvidia"
    std::string machine;        // "orin"
    std::string platformKey;    // "nvidia_jetpack7.2"
    std::string platformName;   // Human readable description
    std::string l4tRelease;     // "38.0.0"
    int         l4tMajor{0};
    std::string cudaVersion;    // "13.2.0"
    int         cudaMajor{0};
    int         cudaMinor{0};
    std::string description;    // One line summary for the log
};

// All packages the SDK knows about, in preference order (newest first).
const std::vector<StereoPlatformDescriptor> &knownStereoPlatforms();

// Looks up a package description by its key. Returns nullptr when unknown.
const StereoPlatformDescriptor *findStereoPlatform(const std::string &key);

// Detects the platform the process runs on.
//
// The result is advisory: StereoManager still validates the candidate package
// by loading it, because only the loader can tell whether the package's CUDA
// and TensorRT dependencies are actually satisfied.
StereoPlatformInfo detectStereoPlatform();

// Directory name of the package for the given platform key, e.g.
// "nvidia_jetpack7.2".
std::string stereoPlatformDirectoryName(const std::string &platformKey);

}  // namespace stereo
}  // namespace libobsensor
