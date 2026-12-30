#include "core/base/logging.h"

#include <cstdarg>
#include <cstdio>
#include <utility>

namespace core
{

namespace
{

LogSink& Sink()
{
    static LogSink sink = [](LogLevel, const char* func, int line, const std::string& message) {
        printf("%s:%i: %s\n", func, line, message.c_str());
    };
    return sink;
}

} // namespace

void SetLogSink(LogSink sink)
{
    Sink() = std::move(sink);
}

void Log(LogLevel level, const char* func, int line, const char* fmt, ...)
{
    const LogSink& sink = Sink();
    if (!sink)
        return;

    va_list args;
    va_start(args, fmt);
    va_list probe;
    va_copy(probe, args);
    const int length = vsnprintf(nullptr, 0, fmt, args);
    va_end(args);

    if (length < 0)
    {
        va_end(probe);
        return;
    }

    std::string message(static_cast<size_t>(length), '\0');
    vsnprintf(&message[0], message.size() + 1, fmt, probe);
    va_end(probe);

    sink(level, func, line, message);
}

} // namespace core
