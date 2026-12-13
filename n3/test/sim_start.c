/* sim_start.c - entry point and write() for thumb_sim.py (see run.sh) */
#include <string.h>
extern char __bss_start__, __bss_end__;
int main(void);
int _write(int fd, char *p, int n)
{
    (void)fd;
    register char *a __asm("r0") = p; register int b __asm("r1") = n;
    __asm volatile("svc 0" : : "r"(a), "r"(b) : "memory");
    return n;
}
void _start(void)
{
    memset(&__bss_start__, 0, (size_t)(&__bss_end__ - &__bss_start__));
    register int r __asm("r0") = main();
    __asm volatile("svc 1" : : "r"(r));
    for (;;) { }
}
