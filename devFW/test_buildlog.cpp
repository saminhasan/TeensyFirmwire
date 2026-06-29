#include "src/hexlink.h"
#include <cstdio>

int main() {
    uint8_t buf[300];
    size_t n = buildLog(buf, sizeof(buf), 42, "temp=%.1f", 23.4f);
    if (n > 0) {
        printf("OK: wrote %zu bytes\n", n);
        for (size_t i = 0; i < n; i++) printf("%02X ", buf[i]);
        printf("\n");
    }
    return (n > 0) ? 0 : 1;
}
