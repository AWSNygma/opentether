// Header shims so Klipper can compile its MCU sources for a data dictionary
// with an arm-none-eabi-gcc that ships without newlib (Homebrew). Only
// declarations: the objects are compiled, never linked.
#ifndef _SHIM_STRING_H
#define _SHIM_STRING_H
#include <stddef.h>
void *memcpy(void *, const void *, size_t);
void *memmove(void *, const void *, size_t);
void *memset(void *, int, size_t);
int memcmp(const void *, const void *, size_t);
void *memchr(const void *, int, size_t);
size_t strlen(const char *);
int strcmp(const char *, const char *);
char *strcpy(char *, const char *);
#endif
#define ffs __builtin_ffs
