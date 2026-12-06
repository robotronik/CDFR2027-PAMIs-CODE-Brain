#pragma once

#include <chrono>
#include <mutex>

// A value shared between tasks: one task writes it, the others read a copy of the latest write.
// Standard C++ only, so it builds in the host tests too.
template <typename T>
class Shared {
    public:
        void set(const T& value) {
            std::lock_guard<std::mutex> lock(mutex);
            this->value = value;
            written = std::chrono::steady_clock::now();
            hasValue = true;
        }

        // False if never written or written more than maxAge ago: treat the data as absent
        bool get(T* value, std::chrono::milliseconds maxAge = std::chrono::milliseconds::max()) {
            std::lock_guard<std::mutex> lock(mutex);
            // Cast first: converting milliseconds::max() to the clock's nanoseconds would overflow
            auto age = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - written);
            if (!hasValue || age > maxAge) {
                return false;
            }
            *value = this->value;
            return true;
        }

    private:
        std::mutex mutex;
        T value{};
        std::chrono::steady_clock::time_point written;
        bool hasValue = false;
};
