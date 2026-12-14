#include "registry.h"
#include <stddef.h>

member_t *member_find(registry_t r, uint64_t eui)
{
    if (!eui || eui == UINT64_MAX) return NULL;
    for (unsigned i=0; i<r.capacity; ++i)
        if (r.slots[i].eui == eui) return &r.slots[i];
    return NULL;
}

member_t *member_join(registry_t r, uint64_t eui, uint16_t address, bool *changed)
{
    *changed = false;
    if (!eui || eui == UINT64_MAX || !address || address >= 0xfff8) return NULL;
    member_t *m = member_find(r, eui);
    if (!m) {
        for (unsigned i=0; i<r.capacity; ++i) {
            if (!r.slots[i].eui) {
                m = &r.slots[i];
                *m = (member_t){.eui=eui, .interval_sec=60};
                break;
            }
        }
    }
    if (!m) return NULL;
    // Short addresses can be recycled by the network after a device disappears.
    for (unsigned i=0; i<r.capacity; ++i) {
        if (r.slots+i != m && r.slots[i].address == address) {
            r.slots[i].address = 0;
            *changed = true;
        }
    }
    *changed |= m->address != address;
    m->address = address;
    return m;
}

bool member_leave(registry_t r, uint64_t eui)
{
    member_t *m = member_find(r, eui);
    if (!m) return false;
    *m = (member_t){0};
    return true;
}

bool is_fresh(int64_t now_us, int64_t seen_us, unsigned interval_sec)
{
    // Allow one missed cycle and time for sensor conversion, GNSS and association.
    return seen_us > 0 && now_us >= seen_us &&
           now_us - seen_us <= (2LL * interval_sec + 90) * 1000000LL;
}
