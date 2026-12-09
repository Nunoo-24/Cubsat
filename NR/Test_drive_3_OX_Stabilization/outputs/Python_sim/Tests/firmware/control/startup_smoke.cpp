#include "adcs/startup_status.hpp"

#include <cstdio>
#include <cstring>

int main() {
    const auto status = adcs::startup_status();
    // Explicit failures stay active in Release builds (unlike assert).
    if (status.actuation_enabled || status.state_label == nullptr ||
        std::strcmp(status.state_label, "Standby") != 0) {
        std::fputs("FAIL: startup must remain in Standby without actuation\n", stderr);
        return 1;
    }
    if (status.software_name == nullptr || status.software_name[0] == '\0' ||
        status.software_version == nullptr || status.software_version[0] == '\0' ||
        status.shared_contract_version == nullptr ||
        std::strcmp(status.shared_contract_version, "0.3") != 0) {
        std::fputs("FAIL: missing software identity or unexpected contract\n", stderr);
        return 2;
    }
    std::printf("%s version=%s contract=%s state=%s actuation_enabled=false\n",
                status.software_name, status.software_version,
                status.shared_contract_version, status.state_label);
    std::puts("PASS: native C++17 startup boundary (no ESP-IDF runtime)");
    return 0;
}
