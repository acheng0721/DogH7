//用于日志输出的中间件
#include "log.h"
#include <stdarg.h>
#include <stdio.h>

static LogLevel s_runtime_level = LOG_LEVEL_INFO;
static LogSinkFn s_sink;
static void *s_sink_ctx;

void Log_Init(LogLevel runtime_level, LogSinkFn sink, void *sink_ctx)
{
  s_runtime_level = runtime_level;
  s_sink = sink;
  s_sink_ctx = sink_ctx;
}

void Log_SetLevel(LogLevel level)
{
  s_runtime_level = level;
}

LogLevel Log_GetLevel(void)
{
  return s_runtime_level;
}

static char level_char(LogLevel level)
{
  switch (level) {
    case LOG_LEVEL_ERROR: return 'E';
    case LOG_LEVEL_WARN:  return 'W';
    case LOG_LEVEL_INFO:  return 'I';
    case LOG_LEVEL_DEBUG: return 'D';
    default:              return '?';
  }
}

void Log_Write(LogLevel level, const char *tag, const char *fmt, ...)
{
  if (s_sink == NULL || level == LOG_LEVEL_NONE || level > s_runtime_level) {
    return;
  }

  char buf[256];
  int head = snprintf(buf, sizeof(buf), "[%c][%s] ", level_char(level),
                      tag != NULL ? tag : "SYS");
  if (head < 0 || (size_t)head >= sizeof(buf)) {
    return;
  }

  va_list args;
  va_start(args, fmt);
  int body = vsnprintf(buf + head, sizeof(buf) - (size_t)head, fmt, args);
  va_end(args);
  if (body < 0) {
    return;
  }

  size_t used = (size_t)head + (size_t)body;
  if (used >= sizeof(buf) - 2U) {
    used = sizeof(buf) - 3U;
  }
  buf[used++] = '\r';
  buf[used++] = '\n';
  buf[used] = '\0';
  s_sink(buf, used, s_sink_ctx);
}
