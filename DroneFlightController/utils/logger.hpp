#ifndef LOGGER_HPP
#define LOGGER_HPP

#include <string>

#include <fstream>

enum class LogLevel {
    INFO,
    DEBUG,
    ERROR
};

class Logger {
public:
    static void init(const std::string& filename = "");
    static void log(LogLevel level, const std::string& message);
    static void setLevel(LogLevel level);

private:
    static std::ofstream fileStream;
    static LogLevel currentLevel;
};

#endif // LOGGER_HPP
