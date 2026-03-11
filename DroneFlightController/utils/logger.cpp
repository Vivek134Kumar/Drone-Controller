#include "logger.hpp"
#include <iostream>

std::ofstream Logger::fileStream;
LogLevel Logger::currentLevel = LogLevel::INFO;

void Logger::init(const std::string& filename) {
    if (!filename.empty()) {
        fileStream.open(filename);
    }
}

void Logger::log(LogLevel level, const std::string& message) {
    if (level < currentLevel) return;

    std::string prefix;
    switch (level) {
        case LogLevel::INFO:  prefix = "[INFO] "; break;
        case LogLevel::DEBUG: prefix = "[DEBUG] "; break;
        case LogLevel::ERROR: prefix = "[ERROR] "; break;
    }

    std::string output = prefix + message;

    // Log to console
    std::cout << output << std::endl;

    // Log to file if open
    if (fileStream.is_open()) {
        fileStream << output << std::endl;
    }
}

void Logger::setLevel(LogLevel level) {
    currentLevel = level;
}
