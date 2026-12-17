#ifndef DOGH7_LOG_H
#define DOGH7_LOG_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LOG_COMPILE_NONE   (0)
#define LOG_COMPILE_ERROR  (1)
#define LOG_COMPILE_WARN   (2)
#define LOG_COMPILE_INFO   (3)
#define LOG_COMPILE_DEBUG  (4)

typedef enum {
  LOG_LEVEL_NONE  = LOG_COMPILE_NONE,
  LOG_LEVEL_ERROR = LOG_COMPILE_ERROR,
  LOG_LEVEL_WARN  = LOG_COMPILE_WARN,
  LOG_LEVEL_INFO  = LOG_COMPILE_INFO,
  LOG_LEVEL_DEBUG = LOG_COMPILE_DEBUG
} LogLevel;

#ifndef DOGH7_LOG_COMPILE_LEVEL
#define DOGH7_LOG_COMPILE_LEVEL LOG_COMPILE_INFO
#endif

typedef void (*LogSinkFn)(const char *text, size_t length, void *ctx);

void Log_Init(LogLevel runtime_level, LogSinkFn sink, void *sink_ctx);
void Log_SetLevel(LogLevel level);
LogLevel Log_GetLevel(void);
void Log_Write(LogLevel level, const char *tag, const char *fmt, ...);

#if DOGH7_LOG_COMPILE_LEVEL >= 1
#define LOG_E(tag, ...) Log_Write(LOG_LEVEL_ERROR, (tag), __VA_ARGS__)
#else
#define LOG_E(tag, ...) ((void)0)
#endif

#if DOGH7_LOG_COMPILE_LEVEL >= 2
#define LOG_W(tag, ...) Log_Write(LOG_LEVEL_WARN, (tag), __VA_ARGS__)
#else
#define LOG_W(tag, ...) ((void)0)
#endif

#if DOGH7_LOG_COMPILE_LEVEL >= 3
#define LOG_I(tag, ...) Log_Write(LOG_LEVEL_INFO, (tag), __VA_ARGS__)
#else
#define LOG_I(tag, ...) ((void)0)
#endif

#if DOGH7_LOG_COMPILE_LEVEL >= 4
#define LOG_D(tag, ...) Log_Write(LOG_LEVEL_DEBUG, (tag), __VA_ARGS__)
#else
#define LOG_D(tag, ...) ((void)0)
#endif

#ifdef __cplusplus
}
#endif

#endif /* DOGH7_LOG_H */
