#pragma once
#include <fstream>
#include <iostream>
#include <memory>
#include <string>

class Logger
{
public:
    explicit Logger(std::string filename = "", int severity = 2);
    ~Logger();
    void log_info(std::string input);
    void log_info(std::string input, int timestep);
    void log_fatal(std::string input);
    void log_fatal(std::string input, int timestep);
    void log_warning(std::string input);
    void log_warning(std::string input, int timestep);
    void flush();
private:
    int min_severity;
    std::unique_ptr<std::ofstream> file_stream;
    std::ostream* out;
    void log(int severity, const std::string& label, const std::string& input);
};
