#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint64_t eui;
    uint16_t address;
    uint16_t interval_sec;
} member_t;

typedef struct {
    member_t *slots;
    unsigned capacity;
} registry_t;

member_t *member_find(registry_t registry, uint64_t eui);
member_t *member_join(registry_t registry, uint64_t eui, uint16_t address, bool *changed);
bool member_leave(registry_t registry, uint64_t eui);
bool is_fresh(int64_t now_us, int64_t seen_us, unsigned interval_sec);

#ifdef __cplusplus
}
#endif
