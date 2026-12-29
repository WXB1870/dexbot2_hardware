#pragma once
#include <cstddef>
#include <cstdio>
#include <cstring>

static inline int command_is_exact(const char *line, const char *command)
{
    const std::size_t n = std::strlen(command);
    if (std::strncmp(line, command, n) != 0) return 0;
    line += n;
    while (*line == ' ' || *line == '\t' || *line == '\n' || *line == '\r') ++line;
    return *line == '\0';
}

// Bounded, newline-delimited console input. Never execute a truncated command
// or its suffix. The command thread uses select/read, not blocking fgets.
class RtConsoleLine {
public:
    enum class Result { Pending, Complete, Rejected };
    char text[256]{};
    Result push(char c) {
        if (c == '\n') {
            text[size_] = '\0';
            const auto result = rejected_ ? Result::Rejected : Result::Complete;
            size_ = 0; rejected_ = false;
            return result;
        }
        if (c == '\0' || size_ == sizeof(text) - 1) rejected_ = true;
        if (!rejected_) text[size_++] = c;
        return Result::Pending;
    }
private:
    std::size_t size_ = 0;
    bool rejected_ = false;
};

// Written once by main before worker threads start. Errors and safety events
// use unconditional printf; only optional startup details use RT_DEBUG.
inline bool rt_verbose = false;
#define RT_DEBUG(...) do { if (rt_verbose) std::printf(__VA_ARGS__); } while (0)
