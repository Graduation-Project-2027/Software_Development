// newlib-nano in newer toolchains (GCC 12, STM32duino 3.x) links its stdio writer, which needs
// _write. Nothing here prints through stdio (the console writes to Serial directly), so
// anything sent this way is dropped. The Blackpill has the same stub.
#include <stddef.h>

extern "C" int _write(int, char *, int len) {
    return len;
}
