#include <stdio.h>
#include <string.h>
#include "map_store.h"
#include "ff.h"

static uint8_t fileData[32768];
static uint32_t fileSize;
static int failed;

#define CHECK(c) do { if (c) printf("PASS %s\n", #c); else { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failed++; } } while (0)
FRESULT f_open(FIL *f, const char *p, uint8_t mode) { (void)p; f->pos = 0; if ((mode & FA_CREATE_ALWAYS) && !(mode & FA_READ)) fileSize = 0; return FR_OK; }
FRESULT f_read(FIL *f, void *b, UINT n, UINT *r) { if (f->pos + n > fileSize) { *r = 0; return FR_DISK_ERR; } memcpy(b, fileData + f->pos, n); f->pos += n; *r = n; return FR_OK; }
FRESULT f_write(FIL *f, const void *b, UINT n, UINT *w) { if (f->pos + n > sizeof(fileData)) return FR_DISK_ERR; memcpy(fileData + f->pos, b, n); f->pos += n; if (f->pos > fileSize) fileSize = f->pos; *w = n; return FR_OK; }
FRESULT f_lseek(FIL *f, uint32_t p) { f->pos = p; return FR_OK; }
FRESULT f_close(FIL *f) { (void)f; return FR_OK; }
FRESULT f_mkdir(const char *p) { (void)p; return FR_OK; }

#include "../Mid/Src/map_store.c"

int main(void)
{
    MiniMapTile_TypeDef *a;
    MiniMapTile_TypeDef *b;
    MiniMapPath_TypeDef mapPath;
    MiniMapGridPath_TypeDef gridPath;
    MiniMapCell_TypeDef cell;
    uint16_t i;

    MiniMapStore_Init();
    a = MiniMapStore_CreateMap("ORCHARD", "A.MAP", 0, 0);
    b = MiniMapStore_CreateMap("ORCHARD", "B.MAP", 1, 0);
    MiniMapStore_CreateMap("ORCHARD", "C.MAP", 2, 0);
    MiniMapStore_CreateMap("ORCHARD", "D.MAP", 0, 1);
    CHECK(MiniMapStore_GetCount() == 4 && MiniMapStore_GetActive() == a);
    CHECK(!strcmp(a->info.fileName, "A.MAP") && b->info.sign[0] == 1);
    CHECK(MiniMapStore_SetObservation(0, 10, 20, 226352050, 1140905350, 90, 80, 70, 60));
    CHECK(a->info.centerLatE7 == 226352050 && a->info.ultrasonic[0] == 80 && a->info.heading == 90);

    CHECK(MiniMapStore_SetCell(2, 2, MINIMAP_AREA_WALL, 0, 180));
    cell = MiniMapStore_GetCell(2, 2);
    CHECK(cell.flag == MINIMAP_AREA_WALL && !(cell.flags & MINIMAP_CELL_VISITED));
    CHECK(MiniMapStore_RecordPositionCm(0, 0, 90));
    cell = MiniMapStore_GetCell(16, 16);
    CHECK(cell.flag == MINIMAP_AREA_VERIFIED && (cell.flags & MINIMAP_CELL_VISITED) &&
          MiniMapStore_GetHeading(16, 16) == 90);
    CHECK(MiniMapStore_RecordPositionCm(5, 0, 95) && MiniMapStore_RecordPositionCm(-5, 0, 85));
    CHECK(MiniMapStore_GetHeading(17, 16) == 95 && MiniMapStore_GetHeading(15, 16) == 85);
    CHECK(!MiniMapStore_RecordPositionCm(1000, 0, 0));

    CHECK(MiniMapStore_SaveActive("A.MAP"));
    MiniMapStore_ClearCells();
    CHECK(MiniMapStore_LoadActive(0, "A.MAP"));
    CHECK(MiniMapStore_GetCell(2, 2).flag == MINIMAP_AREA_WALL && MiniMapStore_GetHeading(16, 16) == 90);
    fileData[fileSize - 1] ^= 0x80;
    CHECK(!MiniMapStore_LoadActive(0, "A.MAP"));

    CHECK(MiniMapStore_AddRoute(0, 1, 155, 80, 0, 80, 100, 1));
    CHECK(MiniMapStore_AddRoute(1, 2, 155, 80, 0, 80, 100, 1));
    CHECK(MiniMapStore_AddRoute(0, 3, 80, 0, 80, 155, 50, 1));
    CHECK(MiniMapStore_AddRoute(3, 2, 155, 80, 0, 80, 300, 1));
    CHECK(MiniMapStore_GetRouteCount() == 4 && MiniMapStore_GetRoute(0)->distanceCm == 100);
    CHECK(MiniMapStore_PlanMaps(0, 2, &mapPath));
    CHECK(mapPath.count == 3 && mapPath.ids[0] == 0 && mapPath.ids[1] == 1 &&
          mapPath.ids[2] == 2 && mapPath.lengthCm == 200);
    CHECK(a->E == b);

    for (i = 0; i < 3; i++) MiniMapStore_SetCell(1, (uint8_t)i, MINIMAP_AREA_WALL, 0, MINIMAP_HEADING_INVALID);
    CHECK(MiniMapStore_PlanGrid(0, 0, 2, 0, &gridPath));
    CHECK(gridPath.count == 11 && gridPath.lengthCm == 50 && gridPath.x[4] == 1 && gridPath.y[4] == 3);
    MiniMapStore_SetCell(2, 0, MINIMAP_AREA_WALL, 0, MINIMAP_HEADING_INVALID);
    CHECK(!MiniMapStore_PlanGrid(0, 0, 2, 0, &gridPath));

    CHECK(MiniMapStore_SaveCatalog("CATALOG.BIN"));
    MiniMapStore_Init();
    CHECK(MiniMapStore_LoadCatalog("CATALOG.BIN"));
    CHECK(MiniMapStore_GetCount() == 4 && MiniMapStore_GetRouteCount() == 4 &&
          MiniMapStore_GetMap(0)->info.centerLonE7 == 1140905350);
    CHECK(MiniMapStore_PlanMaps(0, 2, &mapPath) && mapPath.lengthCm == 200 && mapPath.ids[1] == 1);
    fileData[20] ^= 0x80;
    CHECK(!MiniMapStore_LoadCatalog("CATALOG.BIN") && MiniMapStore_GetCount() == 0);

    printf("MAP STORE RESULT: %s\n", failed ? "FAIL" : "PASS");
    return failed ? 1 : 0;
}
