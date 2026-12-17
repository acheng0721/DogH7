#ifndef COMM_TRANSPORT_H
#define COMM_TRANSPORT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  void (*service)(void *ctx);
  int (*connected)(void *ctx);
  uint32_t (*session)(void *ctx);
  uint32_t (*read)(void *ctx, uint8_t *data, uint32_t capacity, uint32_t *session);
  int (*send)(void *ctx, const char *data, uint32_t length);
  void (*discard_input)(void *ctx);
} CommTransportOps;

typedef struct {
  const CommTransportOps *ops;
  void *ctx;
} CommTransport;

typedef struct {
  uint32_t (*get_tick_ms)(void *ctx);
  void (*delay_ms)(void *ctx, uint32_t ms);
  void (*wait_irq)(void *ctx);
  void *ctx;
} ClockOps;

#ifdef __cplusplus
}
#endif

#endif /* COMM_TRANSPORT_H */
