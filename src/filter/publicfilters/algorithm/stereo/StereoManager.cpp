// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#include "StereoManager.hpp"

#include "exception/ObException.hpp"
#include "logger/Logger.hpp"
#include "utils/FileUtils.hpp"

#include <algorithm>
#include <cstdlib>
#include <set>

#include <sys/stat.h>
#include <unistd.h>

namespace libobsensor {

namespace {

constexpr const char *kManagerLogPrefix = "[StereoManager]";

// Per-platform packages are relative to the SDK library or executable directory.
constexpr const char *kLibraryRootName = "extensions/stereolib";

// Environment variable that overrides the location of the packages.
constexpr const char *kLibraryRootEnv  = "OB_STEREO_LIB_DIR";

// Directory of the running executable, or an empty string.
std::string executableDirectory() {
    char    buffer[4096] = {0};
    ssize_t length       = ::readlink("/proc/self/exe", buffer, sizeof(buffer) - 1);
    if(length <= 0) {
        return std::string();
    }
    buffer[length] = '\0';
    const std::string path(buffer);
    const auto        position = path.find_last_of('/');
    return position == std::string::npos ? std::string() : path.substr(0, position);
}

// True when the path is an existing directory.
bool directoryExists(const std::string &path) {
    if(path.empty()) {
        return false;
    }
    struct stat info {};
    return ::stat(path.c_str(), &info) == 0 && S_ISDIR(info.st_mode);
}

// Appends a candidate root when it is not already known.
void appendRoot(std::vector<std::string> &roots, const std::string &root) {
    if(root.empty()) {
        return;
    }
    if(std::find(roots.begin(), roots.end(), root) != roots.end()) {
        return;
    }
    roots.push_back(root);
}

}  // namespace

StereoManager &StereoManager::instance() {
    static StereoManager manager;
    return manager;
}

std::vector<std::string> StereoManager::resolveLibraryRootDirectories() {
    // An explicit override always wins.
    const char *override = std::getenv(kLibraryRootEnv);
    if(override && override[0]) {
        return std::vector<std::string>{ override };
    }

    std::vector<std::string> roots;

    // The directory that holds the SDK library. In the packaged Viewer the
    // SDK library and the packages sit next to each other, and in a plain
    // SDK install the packages sit in a sibling directory.
    const std::string sdkDirectory = utils::getCurrentWorkDirectory();
    if(!sdkDirectory.empty()) {
        appendRoot(roots, utils::joinPaths(sdkDirectory, kLibraryRootName));
        appendRoot(roots, utils::joinPaths(sdkDirectory, "../" + std::string(kLibraryRootName)));
        appendRoot(roots, utils::joinPaths(sdkDirectory, "../share/OrbbecSDK/" + std::string(kLibraryRootName)));
    }

    // The directory that holds the running executable.
    const std::string exeDirectory = executableDirectory();
    if(!exeDirectory.empty()) {
        appendRoot(roots, utils::joinPaths(exeDirectory, kLibraryRootName));
        appendRoot(roots, utils::joinPaths(exeDirectory, "../" + std::string(kLibraryRootName)));
        // Legacy path: packages were previously installed under stereo_lib/ next to the executable.
        appendRoot(roots, utils::joinPaths(exeDirectory, "stereo_lib"));
        appendRoot(roots, utils::joinPaths(exeDirectory, "../stereo_lib"));
    }

    // The working directory. The launcher changes into the directory of the
    // executable, so this usually matches the layout above.
    char workingDirectory[4096] = {0};
    if(::getcwd(workingDirectory, sizeof(workingDirectory) - 1)) {
        appendRoot(roots, utils::joinPaths(workingDirectory, kLibraryRootName));
        // Legacy fallback.
        appendRoot(roots, utils::joinPaths(workingDirectory, "stereo_lib"));
    }
    appendRoot(roots, kLibraryRootName);

    // Every candidate is returned, not just the first one that exists: an
    // empty directory must not hide a populated one further down the list.
    return roots;
}

bool StereoManager::isLoaded() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return loaded_;
}

const ::StereoDynamicApiV1 *StereoManager::api() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return library_.isOpen() ? library_.api() : nullptr;
}

stereo::StereoPlatformInfo StereoManager::platform() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return platform_;
}

std::string StereoManager::modelFilePath(const std::string &fileName) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if(modelDirectory_.empty()) {
        return fileName;
    }
    return modelDirectory_ + "/" + fileName;
}

bool StereoManager::ensureLoaded() {
    std::lock_guard<std::mutex> lock(mutex_);
    if(loaded_) {
        return true;
    }
    if(attempted_) {
        return false;
    }
    attempted_ = true;

    platform_ = stereo::detectStereoPlatform();
    rootDirectories_ = resolveLibraryRootDirectories();

    LOG_INFO("{} loading the stereo algorithm: platform={}, roots={}", kManagerLogPrefix,
             platform_.platformKey.empty() ? "unresolved" : platform_.platformKey, rootDirectories_.size());

    const auto candidates = collectPackageCandidates();
    if(candidates.empty()) {
        failureReason_ = "no stereo algorithm package found";
        LOG_ERROR("{} {}", kManagerLogPrefix, failureReason_);
        return false;
    }

    for(const auto &candidate : candidates) {
        std::string error;
        bool        missing = false;
        std::string foundRoot;
        if(tryOpenPackage(candidate, error, missing, foundRoot)) {
            loaded_ = true;
            LOG_INFO("{} stereo algorithm loaded: {}", kManagerLogPrefix, describeLocked());
            return true;
        }
        // A package that is not staged for this platform is expected; only a
        // package that is present but cannot be loaded is worth a warning.
        if(missing) {
            LOG_DEBUG("{} no algorithm package in {}", kManagerLogPrefix, candidate);
        }
        else {
            LOG_WARN("{} skipping package {}: {}", kManagerLogPrefix, candidate, error);
        }
    }

    failureReason_ = "no stereo algorithm package could be loaded";
    LOG_ERROR("{} {} (platform: {})", kManagerLogPrefix, failureReason_, platform_.description);
    return false;
}

std::size_t StereoManager::liveModelCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return liveModels_;
}

bool StereoManager::reload() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if(liveModels_ > 0) {
            // The algorithm package may not be closed while one of its
            // models is still in use.
            LOG_WARN("{} cannot reload while {} algorithm model(s) are in use", kManagerLogPrefix, liveModels_);
            return false;
        }
        loaded_    = false;
        attempted_ = false;
        library_.close();
        packageDirectory_.clear();
        libraryDirectory_.clear();
        modelDirectory_.clear();
        failureReason_.clear();
    }
    return ensureLoaded();
}

std::vector<std::string> StereoManager::collectPackageCandidates() const {
    std::vector<std::string> candidates;
    std::set<std::string>    known;

    auto append = [&candidates, &known](const std::string &candidate) {
        if(candidate.empty() || known.count(candidate) > 0) {
            return;
        }
        known.insert(candidate);
        candidates.push_back(candidate);
    };

    for(const auto &root : rootDirectories_) {
        if(root.empty()) {
            continue;
        }
        // The root may itself be a package directory (an explicit override
        // that points straight at one).
        if(!stereo::findStereoLibraryFile(root).empty()) {
            append(root);
        }

        // The package that matches the detected platform comes first.
        if(!platform_.platformKey.empty()) {
            append(utils::joinPaths(root, stereo::stereoPlatformDirectoryName(platform_.platformKey)));
        }

        // Then the remaining known packages, newest first.
        for(const auto &descriptor : stereo::knownStereoPlatforms()) {
            append(utils::joinPaths(root, stereo::stereoPlatformDirectoryName(descriptor.key)));
        }

        // Finally every other directory in the root, so a package for a
        // platform this SDK does not know yet is still picked up.
        std::vector<std::string> subDirectoryNames;
        utils::forEachSubDirInDirectory(root, [&subDirectoryNames](const std::string &name) { subDirectoryNames.push_back(name); });
        for(const auto &name : subDirectoryNames) {
            append(utils::joinPaths(root, name));
        }
    }

    return candidates;
}

bool StereoManager::tryOpenPackage(const std::string &packageDirectory, std::string &error, bool &missing, std::string &foundRoot) {
    missing                  = false;
    const std::string libraryFile = stereo::findStereoLibraryFile(packageDirectory);
    if(libraryFile.empty()) {
        error   = "no algorithm library in " + packageDirectory;
        missing = true;
        return false;
    }

    std::string openError;
    if(!library_.open(libraryFile, openError)) {
        error = openError;
        return false;
    }

    packageDirectory_ = packageDirectory;
    libraryDirectory_ = packageDirectory + "/lib";
    modelDirectory_   = libraryDirectory_ + "/models";
    // The root is the parent of the package directory.
    const auto separator = packageDirectory.find_last_of('/');
    rootDirectory_      = separator == std::string::npos ? std::string() : packageDirectory.substr(0, separator);
    foundRoot           = rootDirectory_;

    if(!directoryExists(modelDirectory_)) {
        LOG_WARN("{} the package {} has no models directory; the algorithm may fail to load its model", kManagerLogPrefix, packageDirectory_);
    }

    return true;
}

std::shared_ptr<stereo::StereoModel> StereoManager::createModel() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!library_.isOpen()) {
        THROW_IO_EXCEPTION("the stereo algorithm is not loaded");
    }
    // The model keeps the package alive: the manager refuses to reload while
    // a model of it is in use.
    stereo::StereoModel *created = new stereo::StereoModel(library_.api());
    ++liveModels_;
    return std::shared_ptr<stereo::StereoModel>(created, [this](stereo::StereoModel *stereoModel) {
        delete stereoModel;
        std::lock_guard<std::mutex> modelLock(mutex_);
        if(liveModels_ > 0) {
            --liveModels_;
        }
    });
}

bool StereoManager::loadCalibrationJson(const std::string &path, stereo::StereoCalibration &calibration) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!library_.isOpen() || !library_.api()->load_calibration_json) {
        LOG_ERROR("{} the stereo algorithm is not available for reading {}", kManagerLogPrefix, path);
        return false;
    }

    ::StereoDynamicCalibration abi{};
    const int               status = library_.api()->load_calibration_json(path.c_str(), &abi);
    if(status != 0) {
        LOG_ERROR("{} failed to read the stereo calibration {}: {}", kManagerLogPrefix, path, library_.lastError());
        return false;
    }
    calibration = stereo::fromAbiCalibration(abi);
    return true;
}

std::string StereoManager::describe() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return describeLocked();
}

std::string StereoManager::describeLocked() const {
    if(!loaded_) {
        return failureReason_.empty() ? std::string("not loaded") : failureReason_;
    }
    return "package=" + packageDirectory_ + ", library=" + library_.path();
}

}  // namespace libobsensor
