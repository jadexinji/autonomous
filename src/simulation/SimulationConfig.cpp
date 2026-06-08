#include "simulation/SimulationConfig.h"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
std::string trim(const std::string& value) {
    size_t start = 0;
    while (start < value.size() && std::isspace(static_cast<unsigned char>(value[start]))) {
        ++start;
    }

    size_t end = value.size();
    while (end > start && std::isspace(static_cast<unsigned char>(value[end - 1]))) {
        --end;
    }

    return value.substr(start, end - start);
}

std::vector<std::string> split(const std::string& value, char delimiter) {
    std::vector<std::string> result;
    std::stringstream stream(value);
    std::string item;
    while (std::getline(stream, item, delimiter)) {
        result.push_back(trim(item));
    }
    return result;
}

Point parsePoint(const std::string& value, const std::string& key) {
    const std::vector<std::string> parts = split(value, ',');
    if (parts.size() != 2) {
        throw std::runtime_error("Invalid point value for key: " + key);
    }

    return {std::stoi(parts[0]), std::stoi(parts[1])};
}

Obstacle parseObstacle(const std::string& value) {
    const std::vector<std::string> parts = split(value, ',');
    if (parts.size() != 5) {
        throw std::runtime_error("Invalid obstacle value. Expected x,y,vx,vy,radius");
    }

    return {
        std::stod(parts[0]),
        std::stod(parts[1]),
        std::stod(parts[2]),
        std::stod(parts[3]),
        std::stod(parts[4]),
    };
}
}

SimulationConfig SimulationConfig::loadFromFile(const std::string& filePath) {
    std::ifstream file(filePath);
    if (!file) {
        throw std::runtime_error("Failed to open config file: " + filePath);
    }

    SimulationConfig config;
    config.obstacles.clear();

    std::string line;
    int lineNumber = 0;
    while (std::getline(file, line)) {
        ++lineNumber;
        const size_t comment = line.find('#');
        if (comment != std::string::npos) {
            line = line.substr(0, comment);
        }
        line = trim(line);
        if (line.empty()) {
            continue;
        }

        const size_t delimiter = line.find('=');
        if (delimiter == std::string::npos) {
            throw std::runtime_error("Invalid config line " + std::to_string(lineNumber) + ": " + filePath);
        }

        const std::string key = trim(line.substr(0, delimiter));
        const std::string value = trim(line.substr(delimiter + 1));

        if (key == "map") {
            config.mapFile = value;
        } else if (key == "start") {
            config.start = parsePoint(value, key);
        } else if (key == "goal") {
            config.goal = parsePoint(value, key);
        } else if (key == "dt") {
            config.dt = std::stod(value);
        } else if (key == "max_steps") {
            config.maxSteps = std::stoi(value);
        } else if (key == "goal_tolerance") {
            config.goalTolerance = std::stod(value);
        } else if (key == "obstacle") {
            config.obstacles.push_back(parseObstacle(value));
        } else {
            throw std::runtime_error("Unknown config key: " + key);
        }
    }

    return config;
}
