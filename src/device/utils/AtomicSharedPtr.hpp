// Copyright (c) Orbbec Inc. All Rights Reserved.
// Licensed under the MIT License.

#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <utility>

namespace libobsensor {

template <typename T> class AtomicSharedPtr {
public:
    AtomicSharedPtr()                                   = default;
    AtomicSharedPtr(const AtomicSharedPtr &)            = delete;
    AtomicSharedPtr &operator=(const AtomicSharedPtr &) = delete;

    std::shared_ptr<T> load() const {
#ifdef OB_HAS_SHARED_PTR_ATOMICS
        return std::atomic_load(&value_);
#else
        std::lock_guard<std::mutex> lock(mutex_);
        return value_;
#endif
    }

    void store(std::shared_ptr<T> value) {
#ifdef OB_HAS_SHARED_PTR_ATOMICS
        std::atomic_store(&value_, std::move(value));
#else
        std::lock_guard<std::mutex> lock(mutex_);
        value_.swap(value);  // Release the previous object after unlocking.
#endif
    }

private:
#ifndef OB_HAS_SHARED_PTR_ATOMICS
    mutable std::mutex mutex_;
#endif
    std::shared_ptr<T> value_;
};

}  // namespace libobsensor
