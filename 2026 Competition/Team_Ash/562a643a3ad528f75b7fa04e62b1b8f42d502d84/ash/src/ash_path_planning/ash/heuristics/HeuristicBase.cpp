#include "HeuristicBase.hpp"

namespace {

constexpr double MB_CONVERSION_FACTOR = 1.0 / (1024 * 1024);

}

namespace ash {
HeuristicBase::HeuristicBase(std::string heuristicName) : _heuristicName(std::move(heuristicName))
{}

void HeuristicBase::printStats(std::ostream& out) const
{
    out << "----" << _heuristicName << "----\n"
        << "Memory usage (MB): " << getMemoryUsage() * MB_CONVERSION_FACTOR << '\n'
        << "Elapsed (s): " << getInitializationTimeSeconds() << '\n';
}

double HeuristicBase::getInitializationTimeSeconds() const
{
    return _elapsedSeconds;
}
}
