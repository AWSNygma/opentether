// Minimal subset of klippy/chelper/compiler.h (Klipper, GPLv3) so the
// golden test can build kin_opentether.c without a Klipper checkout.
#ifndef __COMPILER_H
#define __COMPILER_H
#include <stddef.h>
#define likely(x)       __builtin_expect(!!(x), 1)
#define unlikely(x)     __builtin_expect(!!(x), 0)
#define __visible __attribute__((visibility("default")))
#define container_of(ptr, type, member) ({                      \
        const typeof( ((type *)0)->member ) *__mptr = (ptr);    \
        (type *)( (char *)__mptr - offsetof(type,member) );})
#endif
