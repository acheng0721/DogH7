#ifndef BSP_TYPES_H
#define BSP_TYPES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  BSP_OK = 0,
  BSP_ERROR = 1,
  BSP_BUSY = 2,
  BSP_TIMEOUT = 3,
  BSP_INVALID_PARAM = 4
} BspStatus;

#ifdef __cplusplus
}
#endif

#endif /* BSP_TYPES_H */
