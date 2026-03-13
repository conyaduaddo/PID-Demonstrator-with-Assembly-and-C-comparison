#include "uart.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include <stddef.h>

extern UART_HandleTypeDef huart2;

//Low-level write helper

static inline void uart_write(const char *buf, size_t len)
{
    if (len == 0) return;
    HAL_UART_Transmit(&huart2, (uint8_t*)buf, (uint16_t)len, HAL_MAX_DELAY);
}

//Send a text string as-is
  void sendUART(char *text)
{
    uart_write(text, strlen(text));
}

//Public: send floats as CSV with fixed decimals
 
void sendFloatsAsCSV(float *values, int numValues, int afterpoint)
{
    if (numValues <= 0) { static const char crlf[] = "\r\n"; uart_write(crlf, 2); return; }
    if (afterpoint < 0) afterpoint = 0;
    if (afterpoint > 6) afterpoint = 6;

    uint32_t scale = 1U; for (int i = 0; i < afterpoint; ++i) scale *= 10U;

    char out[256]; size_t pos = 0;

    for (int i = 0; i < numValues; ++i) {
        float v = values[i];

        //Simple isnan/inf guard without <math.h> 
        if (!(v == v) || v > 1e30f || v < -1e30f) v = 0.0f;

        //Round to nearest without lrintf 
        float scaled_f = v * (float)scale;
        int32_t scaled = (int32_t)(scaled_f + (scaled_f >= 0.0f ? 0.5f : -0.5f));

        int32_t ipart = scaled / (int32_t)scale;
        int32_t frac  = scaled % (int32_t)scale; if (frac < 0) frac = -frac;

        if (pos + 24 >= sizeof(out)) { uart_write(out, pos); pos = 0; }

        //An integer only snprintf to help prevent the code from going above 32kb limit
        int n = (afterpoint > 0)
              ? snprintf(&out[pos], sizeof(out) - pos,
                         (i == numValues - 1) ? "%ld.%0*d" : "%ld.%0*d,",
                         (long)ipart, afterpoint, (int)frac)
              : snprintf(&out[pos], sizeof(out) - pos,
                         (i == numValues - 1) ? "%ld" : "%ld,",
                         (long)ipart);
        if (n < 0) n = 0; if ((size_t)n >= sizeof(out) - pos) { uart_write(out, pos); pos = 0; }
        pos += (size_t)n;
    }
    if (pos + 2 >= sizeof(out)) { uart_write(out, pos); pos = 0; }
    out[pos++] = '\r'; out[pos++] = '\n';
    uart_write(out, pos);
}

