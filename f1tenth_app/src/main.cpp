#include <cstring>
#include <exception>
#include <filesystem>
#include <optional>
#include <string>
#include <unistd.h>

#include <spdlog/spdlog.h>

#include <f1tenth_app.hpp>

static std::optional<std::string> json_file;

static int parse_arguments(int argc, char* argv[]) {
    int opt;

    while ((opt = getopt(argc, argv, "c:")) != -1) {
        switch (opt) {
            case 'c':
                if (optarg != nullptr && strlen(optarg) > 0 && std::filesystem::exists(optarg)) {
                    json_file = optarg;
                } else {
                    spdlog::error("Invalid json file provided: {}", optarg ? optarg : "");
                    return 1;
                }
                break;
            case '?':
                spdlog::error("Unknown command line option: -{}", static_cast<char>(optopt));
                return 1;
            default:
                spdlog::error("Could not parse command line arguments.");
                return 1;
        }
    }

    if (!json_file) {
        spdlog::error("Did not receive the required json file argument.");
        return 1;
    }

    return 0;
}

int main(int argc, char* argv[]) {
    int return_code = parse_arguments(argc, argv);
    if (return_code != 0) {
        spdlog::error("Expected Usage: ./f1tenth -c path/to/config.json");
        return return_code;
    }

    try {
        F1tenthApp app(json_file.value());
        app.run();
    } catch (const std::exception& e) {
        spdlog::error("Error in main: {}", e.what());
        return 1;
    }

    return 0;
}
