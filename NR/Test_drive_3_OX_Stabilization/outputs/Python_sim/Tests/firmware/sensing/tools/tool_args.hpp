#pragma once

// HOST-ONLY: tiny key=value argument parser for the sensing tools.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>

class ToolArgs {
public:
    bool parse(int argc, char** argv) {
        for (int i = 0; i < argc; ++i) {
            const std::string a = argv[i];
            const std::size_t eq = a.find('=');
            if (eq == std::string::npos || eq == 0) {
                std::fprintf(stderr, "error: expected key=value, got '%s'\n", a.c_str());
                return false;
            }
            values_[a.substr(0, eq)] = a.substr(eq + 1);
        }
        return true;
    }

    [[nodiscard]] bool has(const std::string& key) const { return values_.count(key) != 0; }

    [[nodiscard]] std::string get(const std::string& key, const std::string& fallback = "") const {
        const auto it = values_.find(key);
        return it == values_.end() ? fallback : it->second;
    }

    [[nodiscard]] std::uint64_t get_u64(const std::string& key, std::uint64_t fallback) const {
        const auto it = values_.find(key);
        if (it == values_.end()) {
            return fallback;
        }
        char* end = nullptr;
        const unsigned long long v = std::strtoull(it->second.c_str(), &end, 10);
        if (end == nullptr || *end != '\0' || it->second.empty() || it->second[0] == '-') {
            std::fprintf(stderr, "error: %s must be a non-negative integer\n", key.c_str());
            std::exit(2);
        }
        return static_cast<std::uint64_t>(v);
    }

    [[nodiscard]] double get_double(const std::string& key, double fallback) const {
        const auto it = values_.find(key);
        if (it == values_.end()) {
            return fallback;
        }
        char* end = nullptr;
        const double v = std::strtod(it->second.c_str(), &end);
        if (end == nullptr || *end != '\0' || it->second.empty()) {
            std::fprintf(stderr, "error: %s must be a number\n", key.c_str());
            std::exit(2);
        }
        return v;
    }

private:
    std::map<std::string, std::string> values_;
};
