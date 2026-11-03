#pragma once
#include <chrono>

#include "IHeuristic.hpp"

namespace ash {

class HeuristicBase : public IHeuristic
{
public:
    HeuristicBase(std::string heuristicName);
    void printStats(std::ostream& out) const override;
    double getInitializationTimeSeconds() const override;

private:
    std::string _heuristicName;

protected:
    double _elapsedSeconds = 0;
};

}
