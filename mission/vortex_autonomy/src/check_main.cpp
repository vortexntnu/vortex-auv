#include <cstdio>
#include <exception>

#include "vortex_autonomy/config.hpp"

/** Finds mistakes in a mission file before the vehicle does. */
int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "check <mission.yaml>\n");
        return 2;
    }
    try {
        const auto file = YAML::LoadFile(argv[1]);
        const auto found = vortex::autonomy::check(file);
        for (const auto& e : found.errors) {
            std::printf("ERROR   %s\n", e.c_str());
        }
        for (const auto& w : found.warnings) {
            std::printf("warning %s\n", w.c_str());
        }
        if (!found.errors.empty()) {
            return 1;
        }
        vortex::autonomy::parse_config(file);  // numbers and the rest
    } catch (const std::exception& e) {
        std::printf("ERROR   %s\n", e.what());
        return 1;
    }
    std::printf("ok\n");
    return 0;
}
