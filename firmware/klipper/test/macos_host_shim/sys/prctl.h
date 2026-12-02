// macOS shim for the Linux-only prctl() used by klippy/chelper/pyhelper.c
#define PR_SET_NAME 15
static inline int prctl(int o, ...) { (void)o; return 0; }
