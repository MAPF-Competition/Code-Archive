#pragma once

namespace pybind11
{

inline void initialize_interpreter()
{
}

class gil_scoped_release
{
public:
    gil_scoped_release() = default;
    ~gil_scoped_release() = default;
};

} // namespace pybind11
