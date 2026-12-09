#include <stdio.h>
#include <string.h>
#include <math.h>
#include "timer.h"
#include "gps.h"

static int failed;
#define CHECK(c) do { if (c) printf("PASS %s\n", #c); else { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failed++; } } while (0)

#include "../Program/Source/gps.c"

static uint8_t MakeNmea(char *out, const char *body)
{
    uint8_t checksum = 0;
    const char *p;
    out[0] = '$';
    strcpy(out + 1, body);
    for (p = body; *p; p++) checksum ^= (uint8_t)*p;
    sprintf(out + strlen(out), "*%02X\r\n", checksum);
    return (uint8_t)strlen(out);
}

static void Feed(const char *data, uint8_t length)
{
    memcpy(s_dmaBuf, data, length);
    s_dmaLastPos = 0;
    gpsDmaCounter = (uint16_t)(GPS_DMA_BUF_SIZE - length);
    GPS_Process();
}

int main(void)
{
    char gga[128];
    char rmc[128];
    char burst[256];
    char bad[128];
    uint8_t ggaLength;
    uint8_t rmcLength;
    GPS_DataTypeDef *gps;

    GPS_Init();
    CHECK(GPS_BaudRate == 115200 && testUsartBaud[3] == 115200);

    ggaLength = MakeNmea(gga, "GBGGA,123519,2238.1123,N,11405.4321,E,5,18,0.6,45.6,M,0.0,M,,");
    rmcLength = MakeNmea(rmc, "GNRMC,123520,A,2238.1123,N,11405.4321,E,2.0,84.4,230326,,,A");
    memcpy(burst, gga, ggaLength);
    memcpy(burst + ggaLength, rmc, rmcLength);
    Feed(burst, (uint8_t)(ggaLength + rmcLength));
    gps = GPS_GetData();

    CHECK(GPS_GetGgaCount() == 1 && GPS_GetRmcCount() == 1);
    CHECK(gps->valid && gps->fixQuality == 5 && gps->satellites == 18);
    CHECK(fabs(gps->latitude - 22.635205) < 0.00002 && fabs(gps->longitude - 114.090535) < 0.00002);
    CHECK(gps->latE7 == 226352050 && gps->lonE7 == 1140905350);
    CHECK(fabs(gps->hdop - 0.6f) < 0.01f && fabs(gps->altitude - 45.6f) < 0.01f);
    CHECK(fabs(gps->speedKmh - 3.704f) < 0.001f && fabs(gps->course - 84.4f) < 0.01f);
    CHECK(gps->hour == 12 && gps->minute == 35 && gps->second == 20);
    CHECK(gps->year == 2026 && gps->month == 3 && gps->day == 23);
    CHECK(!strcmp(GPS_GetTalker(), "GN"));
    CHECK(!strncmp(GPS_GetLastGGA(), "$GBGGA", 6) && !strncmp(GPS_GetLastRMC(), "$GNRMC", 6));
    CHECK(GPS_GetChecksumErrors() == 0 && GPS_GetQueueDropped() == 0);

    strcpy(bad, gga);
    bad[ggaLength - 4] = '0';
    bad[ggaLength - 3] = '0';
    Feed(bad, ggaLength);
    CHECK(GPS_GetChecksumErrors() == 1 && GPS_GetGgaCount() == 1);
    CHECK(!strncmp(GPS_GetLastGGA(), "$GBGGA", 6));

    ggaLength = MakeNmea(gga, "BDGGA,123521,2238.1123,N,11405.4321,E,1,8,1.2,46.0,M,0.0,M,,");
    Feed(gga, ggaLength);
    CHECK(GPS_GetGgaCount() == 2 && !strcmp(GPS_GetTalker(), "BD") && gps->fixQuality == 1 && gps->satellites == 8);

    printf("GPS RESULT: %s\n", failed ? "FAIL" : "PASS");
    return failed ? 1 : 0;
}
