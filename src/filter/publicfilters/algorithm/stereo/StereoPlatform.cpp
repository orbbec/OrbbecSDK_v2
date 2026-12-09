// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "StereoPlatform.hpp"

#include "logger/Logger.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

#include <unistd.h>

namespace libobsensor {
namespace stereo {

namespace {

constexpr const char *kTegraReleaseFile = "/etc/nv_tegra_release";
constexpr const char *kDeviceTreeModel  = "/proc/device-tree/model";
constexpr const char *kCudaVersionJson  = "/usr/local/cuda/version.json";
constexpr const char *kCudaVersionText  = "/usr/local/cuda/version.txt";
constexpr const char *kCudaHeader       = "/usr/local/cuda/include/cuda.h";
constexpr const char *kCudaSymlink      = "/usr/local/cuda";

std::string toLower(const std::string &value) {
    std::string result = value;
    std::transform(result.begin(), result.end(), result.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return result;
}

// Reads a whole (small) text file. Returns false when it cannot be opened.
bool readTextFile(const std::string &path, std::string &content) {
    std::ifstream file(path.c_str(), std::ios::in | std::ios::binary);
    if(!file.is_open()) {
        return false;
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    content = buffer.str();
    return true;
}

// Extracts the value that follows "tag" in a key/value style text.
// Example: parseTaggedValue("REVISION: 3.0, GCID: 1", "REVISION:", value)
// yields value == "3.0".
bool parseTaggedValue(const std::string &text, const std::string &tag, std::string &value) {
    const auto position = text.find(tag);
    if(position == std::string::npos) {
        return false;
    }
    size_t start = position + tag.size();
    while(start < text.size() && (text[start] == ' ' || text[start] == '\t')) {
        ++start;
    }
    size_t end = start;
    while(end < text.size() && text[end] != ',' && text[end] != ' ' && text[end] != '\t' && text[end] != '\n' && text[end] != '\r') {
        ++end;
    }
    if(end == start) {
        return false;
    }
    value = text.substr(start, end - start);
    return true;
}

// Parses a "major.minor[.patch]" version string.
bool parseVersion(const std::string &text, int &major, int &minor) {
    if(text.empty()) {
        return false;
    }
    major = 0;
    minor = 0;
    size_t index = 0;
    try {
        major       = std::stoi(text, &index);
        if(index < text.size() && text[index] == '.') {
            ++index;
            minor = std::stoi(text.substr(index));
        }
    }
    catch(const std::exception &) {
        return false;
    }
    return major > 0;
}

// Reads the CUDA runtime version from the toolkit installation.
//
// The lookup order prefers sources that do not need a process spawn:
// version.json, then cuda.h, then version.txt, then the /usr/local/cuda
// symlink target.
bool detectCudaVersion(std::string &version, int &major, int &minor) {
    std::string content;

    // 1. /usr/local/cuda/version.json -> "cuda" : { "version" : "13.2.0", ... }
    if(readTextFile(kCudaVersionJson, content)) {
        // The file describes several toolkits; read the version of the
        // CUDA runtime itself.
        size_t      searchFrom = 0;
        const auto cudaKey     = content.find("\"cuda\"");
        if(cudaKey != std::string::npos) {
            searchFrom = cudaKey;
        }
        const auto key = content.find("\"version\"", searchFrom);
        if(key != std::string::npos) {
            const auto colon = content.find(':', key);
            if(colon != std::string::npos) {
                const auto open  = content.find('"', colon);
                const auto close = open == std::string::npos ? std::string::npos : content.find('"', open + 1);
                if(open != std::string::npos && close != std::string::npos) {
                    const auto parsed = content.substr(open + 1, close - open - 1);
                    if(parseVersion(parsed, major, minor)) {
                        version = parsed;
                        return true;
                    }
                }
            }
        }
    }

    // 2. /usr/local/cuda/include/cuda.h -> #define CUDA_VERSION 13020
    //    (the runtime header declares CUDART_VERSION; both spellings are
    //    accepted because the toolkit may only ship one of them)
    if(readTextFile(kCudaHeader, content)) {
        size_t key = content.find("CUDART_VERSION");
        if(key == std::string::npos) {
            key = content.find("CUDA_VERSION");
        }
        if(key != std::string::npos) {
            const auto end = content.find('\n', key);
            const auto line = content.substr(key, end == std::string::npos ? std::string::npos : end - key);
            size_t      numberStart = line.find_first_of("0123456789");
            if(numberStart != std::string::npos) {
                const int packed = std::atoi(line.c_str() + numberStart);
                major            = packed / 1000;
                minor            = (packed % 1000) / 10;
                if(major > 0) {
                    version = std::to_string(major) + "." + std::to_string(minor);
                    return true;
                }
            }
        }
    }

    // 3. /usr/local/cuda/version.txt -> "CUDA Version 13.2.0"
    if(readTextFile(kCudaVersionText, content)) {
        // The version follows the "Version" keyword.
        size_t start = 0;
        const auto keyword = content.find("Version");
        if(keyword != std::string::npos) {
            start = keyword + std::strlen("Version");
        }
        while(start < content.size() && !std::isdigit(static_cast<unsigned char>(content[start]))) {
            ++start;
        }
        if(start < content.size()) {
            size_t end = start;
            while(end < content.size() && (std::isdigit(static_cast<unsigned char>(content[end])) || content[end] == '.')) {
                ++end;
            }
            const auto parsed = content.substr(start, end - start);
            if(parseVersion(parsed, major, minor)) {
                version = parsed;
                return true;
            }
        }
    }

    // 4. /usr/local/cuda -> "cuda-13.2"
    char buffer[256] = {0};
    const auto length = ::readlink(kCudaSymlink, buffer, sizeof(buffer) - 1);
    if(length > 0) {
        const std::string target(buffer, static_cast<size_t>(length));
        const auto        dash = target.find_last_of('-');
        if(dash != std::string::npos) {
            const auto parsed = target.substr(dash + 1);
            if(parseVersion(parsed, major, minor)) {
                version = parsed;
                return true;
            }
        }
    }

    return false;
}

// Reads the L4T release from /etc/nv_tegra_release.
//
// Example: "# R36 (release), REVISION: 3.0, GCID: 33613450, ERELEASE: 36.3.0, ..."
bool detectL4TRelease(std::string &release, int &major) {
    std::string content;
    if(!readTextFile(kTegraReleaseFile, content)) {
        return false;
    }

    // The release number follows the "R" prefix, e.g. "R36".
    const auto rPosition = content.find('R');
    if(rPosition != std::string::npos) {
        size_t index = rPosition + 1;
        int    value = 0;
        while(index < content.size() && std::isdigit(static_cast<unsigned char>(content[index]))) {
            value = value * 10 + (content[index] - '0');
            ++index;
        }
        major = value;
    }

    std::string eraRelease;
    if(parseTaggedValue(content, "ERELEASE:", eraRelease)) {
        release = eraRelease;
    }
    else {
        std::string revision;
        if(parseTaggedValue(content, "REVISION:", revision)) {
            release = std::to_string(major) + "." + revision;
        }
    }
    return major > 0;
}

// Reads the board model from the device tree, e.g.
// "NVIDIA Jetson AGX Orin Developer Kit".
bool detectMachine(std::string &machine) {
    std::string content;
    if(!readTextFile(kDeviceTreeModel, content)) {
        return false;
    }
    const auto lowered = toLower(content);
    if(lowered.find("orin") != std::string::npos) {
        machine = "orin";
    }
    else if(lowered.find("xavier") != std::string::npos) {
        machine = "xavier";
    }
    else if(lowered.find("jetson") != std::string::npos) {
        machine = "jetson";
    }
    return !machine.empty();
}

}  // namespace

const std::vector<StereoPlatformDescriptor> &knownStereoPlatforms() {
    // Newest first: the manager prefers the newest package that the running
    // platform can actually load.
    static const std::vector<StereoPlatformDescriptor> platforms = {
        // JetPack 7.x ships CUDA 13.x and L4T 38 or newer.
        { "nvidia_jetpack7.2", "NVIDIA Jetson Orin (JetPack 7.2, CUDA 13.2)", 13, 38, 99 },
        // JetPack 6.x ships CUDA 12.x and L4T 36/37. The 6.2 package is
        // binary compatible with the whole 6.x family (CUDA 12.6, TensorRT 10.3).
        { "nvidia_jetpack6.2", "NVIDIA Jetson Orin (JetPack 6.2, CUDA 12.6)", 12, 35, 37 },
    };
    return platforms;
}

const StereoPlatformDescriptor *findStereoPlatform(const std::string &key) {
    const auto lowered = toLower(key);
    for(const auto &platform : knownStereoPlatforms()) {
        if(lowered == platform.key) {
            return &platform;
        }
    }
    return nullptr;
}

std::string stereoPlatformDirectoryName(const std::string &platformKey) {
    return toLower(platformKey);
}

StereoPlatformInfo detectStereoPlatform() {
    StereoPlatformInfo info;

    // An explicit override always wins: it is the escape hatch for
    // unsupported combinations and for reproducible testing.
    const char *overrideKey = std::getenv("OB_STEREO_PLATFORM");
    if(overrideKey && overrideKey[0]) {
        info.platformKey  = toLower(overrideKey);
        info.detected     = true;
        info.vendor       = "nvidia";
        info.description  = "forced by OB_STEREO_PLATFORM=" + info.platformKey;
        const auto *known = findStereoPlatform(info.platformKey);
        info.platformName = known ? known->displayName : info.platformKey;
        LOG_INFO("Stereo platform: {} (OB_STEREO_PLATFORM override)", info.description);
        return info;
    }

    detectMachine(info.machine);
    detectL4TRelease(info.l4tRelease, info.l4tMajor);
    detectCudaVersion(info.cudaVersion, info.cudaMajor, info.cudaMinor);

    const auto &platforms = knownStereoPlatforms();
    const StereoPlatformDescriptor *selected = nullptr;

    // The CUDA runtime is the decisive signal: JetPack 6.x always ships
    // CUDA 12.x and JetPack 7.x always ships CUDA 13.x, while the L4T
    // release numbers of the two families do not overlap.
    if(info.cudaMajor > 0) {
        for(const auto &platform : platforms) {
            if(platform.cudaMajor == info.cudaMajor) {
                selected = &platform;
                break;
            }
        }
    }
    if(!selected && info.l4tMajor > 0) {
        for(const auto &platform : platforms) {
            if(info.l4tMajor >= platform.l4tMajorMin && info.l4tMajor <= platform.l4tMajorMax) {
                selected = &platform;
                break;
            }
        }
    }

    if(selected) {
        info.detected     = true;
        info.platformKey  = selected->key;
        info.platformName = selected->displayName;
    }

    std::ostringstream description;
    description << "machine=" << (info.machine.empty() ? "unknown" : info.machine);
    if(info.l4tMajor > 0) {
        description << ", l4t=" << info.l4tRelease;
    }
    if(info.cudaMajor > 0) {
        description << ", cuda=" << info.cudaVersion;
    }
    description << ", package=" << (info.platformKey.empty() ? "unresolved" : info.platformKey);
    info.description = description.str();

    LOG_INFO("Stereo platform: {}", info.description);
    return info;
}

}  // namespace stereo
}  // namespace libobsensor
