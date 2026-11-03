#pragma once
#include <sstream>
#include <string>

#include "../core/types.h"

namespace rovnou {

struct TraceEvent {
    Tick tick = 0;
    AgentId agent = kNoAgent;
    Cell loc = kNoCell;
    std::string tag;

    std::string to_json_line() const {
        std::ostringstream out;
        out << "[ROVNOU:TRACE] {";
        out << "\"tick\":" << tick;
        out << ",\"agent\":" << agent;
        out << ",\"loc\":" << loc;
        out << ",\"tag\":\"" << tag << "\"";
        out << '}';
        return out.str();
    }
};

}  // namespace rovnou
