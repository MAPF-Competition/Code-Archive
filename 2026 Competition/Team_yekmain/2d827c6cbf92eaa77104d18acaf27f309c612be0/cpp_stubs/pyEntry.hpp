#pragma once

#include <stdexcept>

#include "Entry.h"

class Executor;

class pyEntry : public Entry
{
public:
    pyEntry(bool, bool, bool) : Entry()
    {
        throw std::runtime_error("Python runtime support is unavailable in this build");
    }

    Executor* get_executor()
    {
        return nullptr;
    }
};
