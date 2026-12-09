// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include "stereo_dynamic.h"

#include <string>

// ---------------------------------------------------------------------------
// Dynamic loading of the stereo algorithm package.
//
// The algorithm is never linked at build time. It is opened at runtime with
// dlopen() and reached exclusively through the C ABI table that the library
// exposes via stereo_get_dynamic_api().
//
// The handle is opened with RTLD_NODELETE: the algorithm initializes CUDA and
// TensorRT state that cannot be torn down safely, so the library stays
// resident for the lifetime of the process. The ABI documents the same
// requirement ("destroy all handles before dlclose").
// ---------------------------------------------------------------------------

namespace libobsensor {
namespace stereo {

// RAII wrapper around dlopen()/dlsym()/dlclose().
class DynamicLibrary {
public:
    DynamicLibrary() = default;
    ~DynamicLibrary();

    DynamicLibrary(const DynamicLibrary &)            = delete;
    DynamicLibrary &operator=(const DynamicLibrary &) = delete;

    // Opens the shared object. Returns false and fills error() on failure.
    bool open(const std::string &path, std::string &error);

    // Resolves a symbol, or nullptr when it is not exported.
    void *symbol(const char *name) const;

    void close() noexcept;

    bool               isOpen() const { return handle_ != nullptr; }
    const std::string &path() const { return path_; }
    const std::string &error() const { return error_; }

private:
    void       *handle_{nullptr};
    std::string path_;
    std::string error_;
};

// A loaded algorithm package together with the ABI table it exposes.
class StereoLibrary {
public:
    // Opens the package and resolves the ABI table. Returns false and fills
    // error() when the library cannot be opened, does not export the ABI
    // entry point, or reports an ABI version this SDK does not understand.
    bool open(const std::string &libraryPath, std::string &error);

    void close() noexcept;

    bool isOpen() const { return api_ != nullptr; }

    // The ABI table, owned by the library. Valid until close().
    const StereoDynamicApiV1 *api() const { return api_; }

    const std::string &path() const { return library_.path(); }
    const std::string &error() const { return library_.error(); }

    // Last error reported by the algorithm, or an empty string.
    std::string lastError() const;

private:
    DynamicLibrary          library_;
    const StereoDynamicApiV1 *api_{nullptr};
};

// Locates the algorithm library inside a package directory.
//
// A package directory has the layout
//   <package>/lib/libstereo_model.so[.<version>]
// The development symlink is preferred; otherwise the highest versioned
// file is used. Returns an empty string when the package has no library.
std::string findStereoLibraryFile(const std::string &packageDirectory);

}  // namespace stereo
}  // namespace libobsensor
