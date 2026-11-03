#include "Logger.h"

Logger::Logger(std::string filename, int severity)
    : min_severity(severity), out(&std::cout)
{
    if (!filename.empty())
    {
        file_stream = std::make_unique<std::ofstream>(filename, std::ios::out | std::ios::trunc);
        if (file_stream && file_stream->is_open())
            out = file_stream.get();
    }
}
Logger::~Logger(){ flush(); }
void Logger::log(int severity, const std::string& label, const std::string& input)
{
    if (severity < min_severity) return;
    (*out) << "[" << label << "] " << input << std::endl;
}
void Logger::log_info(std::string input){ log(2, "info", input); }
void Logger::log_info(std::string input, int timestep){ log_info("[timetick=" + std::to_string(timestep) + "] " + input); }
void Logger::log_fatal(std::string input){ log(5, "fatal", input); }
void Logger::log_fatal(std::string input, int timestep){ log_fatal("[timetick=" + std::to_string(timestep) + "] " + input); }
void Logger::log_warning(std::string input){ log(3, "warning", input); }
void Logger::log_warning(std::string input, int timestep){ log_warning("[timetick=" + std::to_string(timestep) + "] " + input); }
void Logger::flush(){ if (out) out->flush(); }
