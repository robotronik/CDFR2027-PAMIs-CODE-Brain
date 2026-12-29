#pragma once

#include <chrono>
#include <mutex>
#include <optional>

// A value shared between tasks: one task writes it, the others read a copy of the latest write
template <typename T>
class Shared {
    public:
        void set(const T& value) {
            std::lock_guard<std::mutex> lock(mutex);
            this->value = value;
            written = std::chrono::steady_clock::now();
        }

        void clear() {
            std::lock_guard<std::mutex> lock(mutex);
            value.reset();
        }

        // False if never written, cleared, or written more than maxAge ago: treat the data as absent
        bool get(T* value, std::chrono::milliseconds maxAge = std::chrono::milliseconds::max()) {
            std::lock_guard<std::mutex> lock(mutex);
            auto age = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - written);
            if (!this->value || age > maxAge) {
                return false;
            }
            *value = *this->value;
            return true;
        }

    private:
        std::mutex mutex;
        std::optional<T> value;
        std::chrono::steady_clock::time_point written;
};
