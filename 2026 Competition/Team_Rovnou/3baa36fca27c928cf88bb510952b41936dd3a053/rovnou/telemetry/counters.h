#pragma once
#include <cstdint>
#include <map>
#include <sstream>
#include <string>

namespace rovnou {

class CounterRegistry {
  public:
    CounterRegistry increment(const std::string& name, std::int64_t delta) const {
        CounterRegistry next = *this;
        next.values_[name] += delta;
        return next;
    }

    std::int64_t value(const std::string& name) const {
        const auto it = values_.find(name);
        return it == values_.end() ? 0 : it->second;
    }

    std::string to_json_line(const std::string& prefix) const {
        std::ostringstream out;
        out << prefix << " {";
        bool first = true;
        for (const auto& entry : values_) {
            if (!first) out << ',';
            first = false;
            out << '"' << entry.first << "\":" << entry.second;
        }
        out << '}';
        return out.str();
    }

  private:
    std::map<std::string, std::int64_t> values_;
};

}  // namespace rovnou
