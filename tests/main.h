#ifndef MAIN_H
#define MAIN_H
#include <stdint.h>
#include <stdbool.h>
uint32_t mock_now(void);
uint32_t host_primask_get(void);
void host_primask_disable(void);
void host_primask_set(uint32_t m);
#define HAL_GetTick() mock_now()
#define __get_PRIMASK() host_primask_get()
#define __disable_irq() host_primask_disable()
#define __set_PRIMASK(m) host_primask_set(m)
#endif
