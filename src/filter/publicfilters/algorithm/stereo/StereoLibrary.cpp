// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "StereoLibrary.hpp"
#include "StereoTypes.hpp"

#include <algorithm>
#include <cstring>
#include <vector>

#include <dirent.h>
#include <dlfcn.h>
#include <sys/stat.h>

namespace libobsensor {
namespace stereo {

namespace {

// Compares two "libstereo_model.so.<a>.<b>.<c>" file names by version.
bool isVersionedLibraryName(const std::string &name) {
    static const std::string prefix = "libstereo_model.so.";
    if(name.size() <= prefix.size() || name.compare(0, prefix.size(), prefix) != 0) {
        return false;
    }
    // Every remaining character has to be a digit or a dot.
    for(size_t index = prefix.size(); index < name.size(); ++index) {
        const char c = name[index];
        if(c != '.' && (c < '0' || c > '9')) {
            return false;
        }
    }
    return true;
}

// Extracts the version tuple of a "libstereo_model.so.<a>.<b>.<c>" name.
std::vector<int> parseVersionTuple(const std::string &name) {
    static const std::string prefix = "libstereo_model.so.";
    std::vector<int>           version;
    if(name.size() <= prefix.size()) {
        return version;
    }
    size_t index = prefix.size();
    while(index <= name.size()) {
        const auto dot  = name.find('.', index);
        const auto part = name.substr(index, dot == std::string::npos ? std::string::npos : dot - index);
        if(!part.empty() && part.find_first_not_of("0123456789") == std::string::npos) {
            version.push_back(static_cast<int>(std::strtol(part.c_str(), nullptr, 10)));
        }
        else {
            break;
        }
        if(dot == std::string::npos) {
            break;
        }
        index = dot + 1;
    }
    return version;
}

bool fileExists(const std::string &path) {
    struct stat info {};
    return ::stat(path.c_str(), &info) == 0 && S_ISREG(info.st_mode);
}

}  // namespace

DynamicLibrary::~DynamicLibrary() {
    close();
}

bool DynamicLibrary::open(const std::string &path, std::string &error) {
    close();

    // RTLD_NODELETE: the algorithm owns CUDA and TensorRT state that cannot
    // be released safely, so the library must stay resident.
    const int flags = RTLD_NOW | RTLD_LOCAL | RTLD_NODELETE;
    handle_          = ::dlopen(path.c_str(), flags);
    if(!handle_) {
        const char *message = ::dlerror();
        error               = message ? message : "dlopen failed";
        return false;
    }
    path_ = path;
    error_.clear();
    return true;
}

void *DynamicLibrary::symbol(const char *name) const {
    if(!handle_ || !name) {
        return nullptr;
    }
    ::dlerror();
    void *address = ::dlsym(handle_, name);
    const char *error = ::dlerror();
    if(error) {
        return nullptr;
    }
    return address;
}

void DynamicLibrary::close() noexcept {
    if(handle_) {
        ::dlclose(handle_);
        handle_ = nullptr;
    }
    path_.clear();
    error_.clear();
}

bool StereoLibrary::open(const std::string &libraryPath, std::string &error) {
    close();

    if(!library_.open(libraryPath, error)) {
        return false;
    }

    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast) -- dlsym() returns void*; reinterpret_cast is the only portable way to obtain a typed function pointer
    auto getter = reinterpret_cast<StereoGetDynamicApiFn>(library_.symbol("stereo_get_dynamic_api"));
    if(!getter) {
        error = "the library does not export stereo_get_dynamic_api()";
        library_.close();
        return false;
    }

    const StereoDynamicApiV1 *api = getter(STEREO_DYNAMIC_ABI_V1);
    if(!api) {
        error = "the library does not provide the version 1 dynamic API";
        library_.close();
        return false;
    }
    if(api->abi_version != STEREO_DYNAMIC_ABI_V1) {
        error = "unsupported dynamic API version " + std::to_string(api->abi_version);
        library_.close();
        return false;
    }
    // The base of the v1 table has to be complete. Everything that follows
    // it was appended later, so those entry points are only read after the
    // reported table size proves that they are there.
    const size_t baseSize = offsetof(StereoDynamicApiV1, get_version_info);
    if(api->struct_size < baseSize) {
        error = "the dynamic API table is truncated";
        library_.close();
        return false;
    }

    // The entry points the SDK relies on. The ones in the appended part of
    // the table are checked against the reported size first: reading them
    // from a shorter table would read past its end.
    const bool hasBase = api->create && api->destroy && api->prepare && api->initialize && api->load_calibration_json && api->get_rectified_params
                         && api->infer_disp && api->set_confidence_threshold && api->last_error;
    const bool hasAppended = stereoDynamicHasField(api, get_pre_rectified_params) && api->get_pre_rectified_params
                             && stereoDynamicHasField(api, get_d2c_params) && api->get_d2c_params
                             && stereoDynamicHasField(api, rectify_yuyv) && api->rectify_yuyv
                             && stereoDynamicHasField(api, cuda_data_to_cpu) && api->cuda_data_to_cpu
                             && stereoDynamicHasField(api, set_depth_truncation) && api->set_depth_truncation;
    if(!hasBase || !hasAppended) {
        error = "the dynamic API table is missing mandatory entry points";
        library_.close();
        return false;
    }

    api_ = api;
    return true;
}

void StereoLibrary::close() noexcept {
    api_ = nullptr;
    library_.close();
}

std::string StereoLibrary::lastError() const {
    if(!api_ || !api_->last_error) {
        return std::string();
    }
    const char *message = api_->last_error();
    return message ? std::string(message) : std::string();
}

std::string findStereoLibraryFile(const std::string &packageDirectory) {
    if(packageDirectory.empty()) {
        return std::string();
    }

    const std::string libDirectory = packageDirectory + "/lib";

    // The development symlink is what the package ships as its entry point.
    std::string preferred = libDirectory + "/libstereo_model.so";
    if(fileExists(preferred)) {
        return preferred;
    }

    // Otherwise pick the highest versioned library in the package.
    DIR *directory = ::opendir(libDirectory.c_str());
    if(!directory) {
        return std::string();
    }
    std::string bestName;
    std::vector<int> bestVersion;
    while(struct dirent *entry = ::readdir(directory)) {
        // NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-array-to-pointer-decay) -- d_name is a C char array in a POSIX struct; explicit cast documents the intent
        const std::string name(static_cast<const char *>(entry->d_name));
        if(!isVersionedLibraryName(name)) {
            continue;
        }
        std::string candidate = libDirectory;
        candidate += '/';
        candidate += name;
        if(!fileExists(candidate)) {
            continue;
        }
        const auto version = parseVersionTuple(name);
        if(bestName.empty() || version > bestVersion) {
            bestName    = name;
            bestVersion = version;
        }
    }
    ::closedir(directory);

    if(bestName.empty()) {
        return std::string();
    }
    return libDirectory + "/" + bestName;
}

}  // namespace stereo
}  // namespace libobsensor
