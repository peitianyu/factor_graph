#ifndef CORE_LOGGING_H
#define CORE_LOGGING_H

#include <functional>
#include <string>

namespace core
{

enum class LogLevel { Debug, Info, Warn, Error };

// 库不决定日志去哪：默认打到 stdout，格式 "func:line: message\n"，
// 使用者可以用 SetLogSink 接管（收集、重定向、静音），传空函数即丢弃全部日志。
using LogSink = std::function<void(LogLevel level, const char* func, int line, const std::string& message)>;

void SetLogSink(LogSink sink);

void Log(LogLevel level, const char* func, int line, const char* fmt, ...);

} // namespace core

#ifdef GRAPH_ENABLE_LOG
#define GRAPH_LOG(...) core::Log(core::LogLevel::Info, __func__, __LINE__, __VA_ARGS__)
#else
#define GRAPH_LOG(...) ((void)0)
#endif

#endif // CORE_LOGGING_H
