#include "map_store.h"
#include "ff.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>

#define MINIMAP_FILE_MAGIC   0x534D4D43UL
#define MINIMAP_FILE_VERSION 1
#define MINIMAP_FILE_TILE    1
#define MINIMAP_FILE_CATALOG 2
#define MINIMAP_LIDAR_SAMPLE_COUNT 180
#define MINIMAP_LIDAR_CONFIRMATIONS 2

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t kind;
    uint16_t count;
    uint16_t routeCount;
    uint32_t crc;
} MiniMapFileHeader_TypeDef;

static MiniMapTile_TypeDef s_maps[MINIMAP_MAX_MAPS];
static MiniMapRoute_TypeDef s_routes[MINIMAP_MAX_ROUTES];
static uint16_t s_mapCount;
static uint16_t s_routeCount;
static uint16_t s_nextId;
static uint16_t s_activeId = MINIMAP_INVALID_ID;
static MiniMapCell_TypeDef s_cells[MINIMAP_H][MINIMAP_W];
static int16_t s_headings[MINIMAP_H][MINIMAP_W];
static uint8_t s_saved[MINIMAP_MAX_MAPS];
static MiniMapStatus_TypeDef s_status;
static char s_mapDirectory[40] = "0:/TASK_1/CARMAP";
static uint8_t s_lastIoResult;
static uint8_t s_crossBlocked;
static uint16_t s_gridCost[MINIMAP_CELL_COUNT];
static uint16_t s_gridPrevious[MINIMAP_CELL_COUNT];
static uint8_t s_gridState[MINIMAP_CELL_COUNT];
static uint8_t s_lidarEvidence[MINIMAP_CELL_COUNT];
static int16_t s_lidarEndpoints[MINIMAP_LIDAR_SAMPLE_COUNT];

static uint32_t MiniMapStore_CrcByte(uint32_t crc, uint8_t value)
{
    uint8_t bit;
    crc ^= value;
    for (bit = 0; bit < 8; bit++)
        crc = (crc >> 1) ^ (0xEDB88320UL & (uint32_t)(-(int32_t)(crc & 1)));
    return crc;
}

static uint32_t MiniMapStore_Crc(uint32_t crc, const void *data, uint32_t size)
{
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t i;
    for (i = 0; i < size; i++) crc = MiniMapStore_CrcByte(crc, bytes[i]);
    return crc;
}

static int MiniMapStore_Index(uint16_t id)
{
    uint16_t i;
    for (i = 0; i < s_mapCount; i++) if (s_maps[i].info.id == id) return i;
    return -1;
}

static uint8_t MiniMapStore_IdentityExists(const char *name, const char *fileName, uint16_t ignoreId)
{
    uint16_t i;
    for (i = 0; i < s_mapCount; i++)
    {
        if (s_maps[i].info.id == ignoreId) continue;
        if (name && !strcmp(s_maps[i].info.name, name)) return 1;
        if (fileName && !strcmp(s_maps[i].info.fileName, fileName)) return 1;
    }
    return 0;
}

static void MiniMapStore_AssignIdentity(MiniMapTile_TypeDef *map, const char *name, const char *fileName)
{
    char base[MINIMAP_NAME_SIZE];
    uint16_t suffix = 0;
    memset(base, 0, sizeof(base));
    if (name && name[0]) strncpy(base, name, sizeof(base) - 1);
    else snprintf(base, sizeof(base), "MAP%04u", (unsigned)map->info.id);
    strncpy(map->info.name, base, sizeof(map->info.name) - 1);
    while (MiniMapStore_IdentityExists(map->info.name, 0, map->info.id))
        snprintf(map->info.name, sizeof(map->info.name), "%.7s_%u", base, (unsigned)++suffix);
    if (fileName && fileName[0]) strncpy(map->info.fileName, fileName, sizeof(map->info.fileName) - 1);
    else snprintf(map->info.fileName, sizeof(map->info.fileName), "M%04u.MAP", (unsigned)map->info.id);
    suffix = 0;
    while (MiniMapStore_IdentityExists(0, map->info.fileName, map->info.id))
        snprintf(map->info.fileName, sizeof(map->info.fileName), "M%04u_%u.MAP",
                 (unsigned)map->info.id, (unsigned)++suffix);
}

static MiniMapTile_TypeDef **MiniMapStore_Link(MiniMapTile_TypeDef *map, uint8_t direction)
{
    if (direction == 0) return &map->N;
    if (direction == 1) return &map->E;
    if (direction == 2) return &map->S;
    return &map->W;
}

static void MiniMapStore_RebuildLinks(void)
{
    uint16_t i;
    for (i = 0; i < s_mapCount; i++)
        s_maps[i].N = s_maps[i].S = s_maps[i].W = s_maps[i].E = 0;
    for (i = 0; i < s_routeCount; i++)
    {
        MiniMapRoute_TypeDef *route = &s_routes[i];
        MiniMapTile_TypeDef *from = MiniMapStore_GetMap(route->from);
        MiniMapTile_TypeDef *to = MiniMapStore_GetMap(route->to);
        int16_t dx;
        int16_t dy;
        uint8_t direction;
        if (!from || !to) continue;
        dx = (int16_t)(to->info.sign[0] - from->info.sign[0]);
        dy = (int16_t)(to->info.sign[1] - from->info.sign[1]);
        if (abs(dx) > abs(dy)) direction = dx >= 0 ? 1 : 3;
        else direction = dy >= 0 ? 0 : 2;
        *MiniMapStore_Link(from, direction) = to;
        if (route->bidirectional) *MiniMapStore_Link(to, (uint8_t)((direction + 2) & 3)) = from;
    }
}

static uint16_t MiniMapStore_Distance(int16_t x1, int16_t y1, int16_t x2, int16_t y2)
{
    int32_t dx = (int32_t)x2 - x1;
    int32_t dy = (int32_t)y2 - y1;
    float distance = sqrtf((float)(dx * dx + dy * dy)) + 0.5f;
    if (distance >= 65535.0f) return 65535;
    return (uint16_t)distance;
}

static uint32_t MiniMapStore_MapHeuristic(uint16_t a, uint16_t b)
{
    MiniMapTile_TypeDef *ma = MiniMapStore_GetMap(a);
    MiniMapTile_TypeDef *mb = MiniMapStore_GetMap(b);
    int32_t dx;
    int32_t dy;
    if (!ma || !mb) return 0;
    dx = (int32_t)ma->info.sign[0] - mb->info.sign[0];
    dy = (int32_t)ma->info.sign[1] - mb->info.sign[1];
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    return (uint32_t)(dx + dy) * MINIMAP_W * MINIMAP_CELL_CM;
}

void MiniMapStore_Init(void)
{
    uint8_t ioBusy = s_status.ioBusy;
    memset(s_maps, 0, sizeof(s_maps));
    memset(s_routes, 0, sizeof(s_routes));
    s_mapCount = 0;
    s_routeCount = 0;
    s_nextId = 0;
    s_activeId = MINIMAP_INVALID_ID;
    memset(s_saved, 0, sizeof(s_saved));
    memset(&s_status, 0, sizeof(s_status));
    s_status.ioBusy = ioBusy;
    s_lastIoResult = 0;
    s_crossBlocked = 0;
    MiniMapStore_ClearCells();
}

uint16_t MiniMapStore_GetCount(void) { return s_mapCount; }

const MiniMapStatus_TypeDef *MiniMapStore_GetStatus(void) { return &s_status; }

void MiniMapStore_SetPose(float xCm, float yCm, float heading)
{
    s_status.xCm = xCm;
    s_status.yCm = yCm;
    s_status.heading = heading;
}

void MiniMapStore_SetIoBusy(uint8_t busy) { s_status.ioBusy = busy ? 1 : 0; }

void MiniMapStore_SetMapDirectory(const char *path)
{
    if (!path || !path[0]) return;
    strncpy(s_mapDirectory, path, sizeof(s_mapDirectory) - 1);
    s_mapDirectory[sizeof(s_mapDirectory) - 1] = 0;
}

const char *MiniMapStore_GetMapDirectory(void) { return s_mapDirectory; }

void MiniMapStore_PauseRecording(uint8_t reason)
{
    s_status.recordOk = 0;
    s_status.pauseReason = reason;
}

void MiniMapStore_RetryCross(void)
{
    s_crossBlocked = 0;
    s_status.crossError = FR_OK;
    if (!s_status.recordOk) s_status.pauseReason = MINIMAP_RECORD_OUTSIDE;
}
uint8_t MiniMapStore_GetLastIoResult(void) { return s_lastIoResult; }

void MiniMapStore_MakeActiveFileNameUnique(void)
{
    MiniMapTile_TypeDef *active = MiniMapStore_GetActive();
    static uint16_t suffix;
    int index;
    if (!active) return;
    do
    {
        snprintf(active->info.fileName, sizeof(active->info.fileName), "M%04u_%u.MAP",
                 (unsigned)active->info.id, (unsigned)++suffix);
    } while (MiniMapStore_IdentityExists(0, active->info.fileName, active->info.id) && suffix < 1000);
    index = MiniMapStore_Index(active->info.id);
    if (index >= 0) s_saved[index] = 0;
}

MiniMapTile_TypeDef *MiniMapStore_GetMap(uint16_t id)
{
    int index = MiniMapStore_Index(id);
    return index >= 0 ? &s_maps[index] : 0;
}

MiniMapTile_TypeDef *MiniMapStore_GetActive(void) { return MiniMapStore_GetMap(s_activeId); }

MiniMapTile_TypeDef *MiniMapStore_GetByIndex(uint16_t index)
{
    return index < s_mapCount ? &s_maps[index] : 0;
}

void MiniMapStore_ClearCells(void)
{
    uint16_t i;
    memset(s_cells, 0, sizeof(s_cells));
    memset(s_lidarEvidence, 0, sizeof(s_lidarEvidence));
    for (i = 0; i < MINIMAP_CELL_COUNT; i++) s_headings[0][i] = MINIMAP_HEADING_INVALID;
    s_status.xCm = 0.0f;
    s_status.yCm = 0.0f;
    s_status.visitedCells = 0;
    s_status.wallCells = 0;
    s_status.lidarHits = 0;
    s_status.lidarDropped = 0;
    s_status.recordOk = 0;
    s_status.pauseReason = MINIMAP_RECORD_NONE;
    s_status.crossPending = 0;
    s_status.crossError = FR_OK;
    s_crossBlocked = 0;
    s_status.revision++;
    {
        MiniMapTile_TypeDef *active = MiniMapStore_GetActive();
        if (active) active->info.centerXCm = active->info.centerYCm = 0;
    }
}

uint8_t MiniMapStore_SelectMap(uint16_t id)
{
    MiniMapTile_TypeDef *map = MiniMapStore_GetMap(id);
    MiniMapTile_TypeDef *previous = MiniMapStore_GetActive();
    if (!map) return 0;
    if (previous && previous != map)
    {
        previous->data = 0;
        previous->headingData = 0;
    }
    s_activeId = id;
    map->data = &s_cells[0][0];
    map->headingData = &s_headings[0][0];
    MiniMapStore_ClearCells();
    return 1;
}

MiniMapTile_TypeDef *MiniMapStore_CreateMap(const char *name, const char *fileName,
                                            int16_t signX, int16_t signY)
{
    MiniMapTile_TypeDef *map;
    if (s_mapCount >= MINIMAP_MAX_MAPS) return 0;
    map = &s_maps[s_mapCount++];
    memset(map, 0, sizeof(*map));
    map->info.id = s_nextId++;
    map->info.sign[0] = signX;
    map->info.sign[1] = signY;
    map->info.heading = MINIMAP_HEADING_INVALID;
    MiniMapStore_AssignIdentity(map, name, fileName);
    s_saved[s_mapCount - 1] = 0;
    if (s_mapCount == 1) MiniMapStore_SelectMap(map->info.id);
    return map;
}

uint8_t MiniMapStore_DeleteMap(uint16_t id)
{
    int index = MiniMapStore_Index(id);
    uint16_t i;
    if (index < 0) return 0;
    for (i = 0; i < s_routeCount; )
    {
        if (s_routes[i].from == id || s_routes[i].to == id)
        {
            memmove(&s_routes[i], &s_routes[i + 1], (s_routeCount - i - 1) * sizeof(s_routes[0]));
            s_routeCount--;
        }
        else i++;
    }
    memmove(&s_maps[index], &s_maps[index + 1], (s_mapCount - (uint16_t)index - 1) * sizeof(s_maps[0]));
    memmove(&s_saved[index], &s_saved[index + 1], s_mapCount - (uint16_t)index - 1);
    s_mapCount--;
    memset(&s_maps[s_mapCount], 0, sizeof(s_maps[0]));
    s_saved[s_mapCount] = 0;
    if (s_activeId == id) s_activeId = MINIMAP_INVALID_ID;
    for (i = 0; i < s_mapCount; i++)
    {
        s_maps[i].data = 0;
        s_maps[i].headingData = 0;
    }
    MiniMapStore_RebuildLinks();
    if (s_activeId == MINIMAP_INVALID_ID && s_mapCount)
        MiniMapStore_SelectMap(s_maps[0].info.id);
    else if (s_activeId != MINIMAP_INVALID_ID)
    {
        MiniMapTile_TypeDef *active = MiniMapStore_GetActive();
        active->data = &s_cells[0][0];
        active->headingData = &s_headings[0][0];
    }
    else MiniMapStore_ClearCells();
    return 1;
}

uint8_t MiniMapStore_SetObservation(uint16_t id, int16_t centerXCm, int16_t centerYCm,
                                    int32_t centerLatE7, int32_t centerLonE7, int16_t heading,
                                    uint16_t front, uint16_t left, uint16_t right)
{
    MiniMapTile_TypeDef *map = MiniMapStore_GetMap(id);
    if (!map) return 0;
    map->info.centerXCm = centerXCm;
    map->info.centerYCm = centerYCm;
    map->info.centerLatE7 = centerLatE7;
    map->info.centerLonE7 = centerLonE7;
    map->info.heading = heading;
    map->info.ultrasonic[0] = front;
    map->info.ultrasonic[1] = left;
    map->info.ultrasonic[2] = right;
    return 1;
}

static void MiniMapStore_ClearWallCell(uint8_t x, uint8_t y, uint8_t verified)
{
    uint16_t index = (uint16_t)y * MINIMAP_W + x;
    s_lidarEvidence[index] = 0;
    if (s_cells[y][x].flag != MINIMAP_AREA_WALL) return;
    if (s_status.wallCells) s_status.wallCells--;
    if (s_cells[y][x].flags & MINIMAP_CELL_VISITED)
    {
        if (s_status.visitedCells) s_status.visitedCells--;
    }
    if (verified)
    {
        s_cells[y][x].flag = MINIMAP_AREA_VERIFIED;
        s_cells[y][x].flags |= MINIMAP_CELL_VISITED;
        s_status.visitedCells++;
    }
    else
    {
        s_cells[y][x].flag = MINIMAP_AREA_UNKNOWN;
        s_cells[y][x].flags &= (uint8_t)~MINIMAP_CELL_VISITED;
    }
    s_headings[y][x] = MINIMAP_HEADING_INVALID;
}

static void MiniMapStore_ClearRayWalls(int32_t startX, int32_t startY, int32_t endX, int32_t endY)
{
    int32_t dx = abs(endX - startX);
    int32_t sx = startX < endX ? 1 : -1;
    int32_t dy = -abs(endY - startY);
    int32_t sy = startY < endY ? 1 : -1;
    int32_t error = dx + dy;
    int32_t x = startX;
    int32_t y = startY;

    while (x != endX || y != endY)
    {
        int32_t twice = 2 * error;
        if (twice >= dy) { error += dy; x += sx; }
        if (twice <= dx) { error += dx; y += sy; }
        if (x == endX && y == endY) break;
        if (x >= 0 && y >= 0 && x < MINIMAP_W && y < MINIMAP_H)
            MiniMapStore_ClearWallCell((uint8_t)x, (uint8_t)y, 0);
    }
}

static void MiniMapStore_ClearBodyWalls(int16_t xCm, int16_t yCm, int16_t heading,
                                        int16_t cellX, int16_t cellY)
{
    float radians = heading * 0.01745329252f;
    float headingSin = sinf(radians);
    float headingCos = cosf(radians);
    int16_t x;
    int16_t y;

    for (y = cellY > 5 ? cellY - 5 : 0; y < MINIMAP_H && y <= cellY + 5; y++)
    {
        for (x = cellX > 5 ? cellX - 5 : 0; x < MINIMAP_W && x <= cellX + 5; x++)
        {
            float deltaX;
            float deltaY;
            float bodyForward;
            float bodyRight;
            if (s_cells[y][x].flag != MINIMAP_AREA_WALL) continue;
            deltaX = (x - MINIMAP_W / 2) * MINIMAP_CELL_CM + MINIMAP_CELL_CM * 0.5f - xCm;
            deltaY = (y - MINIMAP_H / 2) * MINIMAP_CELL_CM + MINIMAP_CELL_CM * 0.5f - yCm;
            bodyForward = deltaX * headingSin + deltaY * headingCos;
            bodyRight = deltaX * headingCos - deltaY * headingSin;
            if (fabsf(bodyForward) <= 19.5f && fabsf(bodyRight) <= 18.5f)
                MiniMapStore_ClearWallCell((uint8_t)x, (uint8_t)y, 1);
        }
    }
}

uint8_t MiniMapStore_SetCell(uint8_t x, uint8_t y, uint8_t area, uint8_t visited, int16_t heading)
{
    if (!MiniMapStore_GetActive() || x >= MINIMAP_W || y >= MINIMAP_H) return 0;
    s_lidarEvidence[(uint16_t)y * MINIMAP_W + x] = 0;
    if (s_cells[y][x].flag == MINIMAP_AREA_WALL && area != MINIMAP_AREA_WALL && s_status.wallCells)
        s_status.wallCells--;
    if (s_cells[y][x].flag != MINIMAP_AREA_WALL && area == MINIMAP_AREA_WALL)
        s_status.wallCells++;
    s_cells[y][x].flag = area;
    s_cells[y][x].flags = visited ? MINIMAP_CELL_VISITED : 0;
    s_headings[y][x] = heading;
    return 1;
}

uint8_t MiniMapStore_RecordCell(uint8_t x, uint8_t y, int16_t heading)
{
    if (!MiniMapStore_GetActive() || x >= MINIMAP_W || y >= MINIMAP_H) return 0;
    if (s_cells[y][x].flag == MINIMAP_AREA_WALL) MiniMapStore_ClearWallCell(x, y, 1);
    else
    {
        s_lidarEvidence[(uint16_t)y * MINIMAP_W + x] = 0;
        if (s_cells[y][x].flag == MINIMAP_AREA_UNKNOWN) s_cells[y][x].flag = MINIMAP_AREA_VERIFIED;
    }
    if (!(s_cells[y][x].flags & MINIMAP_CELL_VISITED)) s_status.visitedCells++;
    s_cells[y][x].flags |= MINIMAP_CELL_VISITED;
    s_headings[y][x] = heading;
    s_status.recordOk = 1;
    return 1;
}

uint8_t MiniMapStore_RecordPositionCm(int16_t xCm, int16_t yCm, int16_t heading)
{
    int16_t cellX = (int16_t)(xCm >= 0 ? xCm / MINIMAP_CELL_CM : (xCm - MINIMAP_CELL_CM + 1) / MINIMAP_CELL_CM);
    int16_t cellY = (int16_t)(yCm >= 0 ? yCm / MINIMAP_CELL_CM : (yCm - MINIMAP_CELL_CM + 1) / MINIMAP_CELL_CM);
    int16_t offsetX;
    int16_t offsetY;
    cellX = (int16_t)(cellX + MINIMAP_W / 2);
    cellY = (int16_t)(cellY + MINIMAP_H / 2);
    if (cellX < 0 || cellY < 0 || cellX >= MINIMAP_W || cellY >= MINIMAP_H)
    {
        s_status.recordOk = 0;
        s_status.pauseReason = s_crossBlocked ? MINIMAP_RECORD_CROSS_ERROR : MINIMAP_RECORD_OUTSIDE;
        if (!s_crossBlocked && !s_status.crossPending)
        {
            offsetX = (int16_t)(cellX - MINIMAP_W / 2);
            offsetY = (int16_t)(cellY - MINIMAP_H / 2);
            if (abs(offsetX) > abs(offsetY))
                s_status.crossDirection = offsetX > 0 ? 1 : 3;
            else
                s_status.crossDirection = offsetY > 0 ? 0 : 2;
            s_status.crossPending = 1;
        }
        return 0;
    }
    if (!s_status.ioBusy) s_status.crossPending = 0;
    if (s_crossBlocked) s_status.crossError = FR_OK;
    s_crossBlocked = 0;
    MiniMapStore_ClearBodyWalls(xCm, yCm, heading, cellX, cellY);
    if (!MiniMapStore_RecordCell((uint8_t)cellX, (uint8_t)cellY, heading)) return 0;
    s_status.pauseReason = MINIMAP_RECORD_NONE;
    return 1;
}

void MiniMapStore_RecordLidar(const uint16_t *distanceMm)
{
    float baseHeading;
    float baseRadians;
    float baseSin;
    float baseCos;
    float poseX;
    float poseY;
    int32_t startX;
    int32_t startY;
    uint16_t angle;
    uint16_t sample;
    uint16_t cell;

    if (!distanceMm || !MiniMapStore_GetActive() || s_status.ioBusy || !s_status.recordOk) return;
    poseX = s_status.xCm;
    poseY = s_status.yCm;
    baseHeading = s_status.heading;
    if (!(poseX >= -32768.0f && poseX <= 32767.0f &&
          poseY >= -32768.0f && poseY <= 32767.0f &&
          baseHeading > -1000000.0f && baseHeading < 1000000.0f)) return;
    baseHeading = fmodf(baseHeading, 360.0f);
    if (baseHeading < 0.0f) baseHeading += 360.0f;
    baseRadians = baseHeading * 0.01745329252f;
    baseSin = sinf(baseRadians);
    baseCos = cosf(baseRadians);
    startX = (int32_t)(poseX / MINIMAP_CELL_CM);
    startY = (int32_t)(poseY / MINIMAP_CELL_CM);
    if (poseX < 0.0f && poseX != (float)(startX * MINIMAP_CELL_CM)) startX--;
    if (poseY < 0.0f && poseY != (float)(startY * MINIMAP_CELL_CM)) startY--;
    startX += MINIMAP_W / 2;
    startY += MINIMAP_H / 2;
    if (startX < 0 || startY < 0 || startX >= MINIMAP_W || startY >= MINIMAP_H) return;

    for (angle = 0; angle < 360u; angle += 2u)
    {
        uint16_t distance = distanceMm[angle];
        float worldAngle;
        float radians;
        float wallX;
        float wallY;
        float distanceCm;
        float deltaX;
        float deltaY;
        float bodyForward;
        float bodyRight;
        int32_t cellX;
        int32_t cellY;

        s_lidarEndpoints[angle / 2] = -1;
        if (distance < 120u || distance > 8000u) continue;
        worldAngle = baseHeading + angle;
        if (worldAngle >= 360.0f) worldAngle -= 360.0f;
        radians = worldAngle * 0.01745329252f;
        distanceCm = ((float)distance + 5.0f) / 10.0f;
        wallX = poseX + distanceCm * sinf(radians);
        wallY = poseY + distanceCm * cosf(radians);
        deltaX = wallX - poseX;
        deltaY = wallY - poseY;
        bodyForward = deltaX * baseSin + deltaY * baseCos;
        bodyRight = deltaX * baseCos - deltaY * baseSin;
        if (fabsf(bodyForward) <= 22.0f && fabsf(bodyRight) <= 21.0f) continue;
        cellX = (int32_t)(wallX / MINIMAP_CELL_CM);
        cellY = (int32_t)(wallY / MINIMAP_CELL_CM);
        if (wallX < 0.0f && wallX != (float)(cellX * MINIMAP_CELL_CM)) cellX--;
        if (wallY < 0.0f && wallY != (float)(cellY * MINIMAP_CELL_CM)) cellY--;
        cellX += MINIMAP_W / 2;
        cellY += MINIMAP_H / 2;
        if (cellX < 0 || cellY < 0 || cellX >= MINIMAP_W || cellY >= MINIMAP_H)
        {
            s_status.lidarDropped++;
            continue;
        }
        s_lidarEndpoints[angle / 2] = (int16_t)(cellY * MINIMAP_W + cellX);
    }

    for (sample = 0; sample < MINIMAP_LIDAR_SAMPLE_COUNT; sample++)
    {
        int16_t endpoint = s_lidarEndpoints[sample];
        if (endpoint >= 0)
            MiniMapStore_ClearRayWalls(startX, startY, endpoint % MINIMAP_W, endpoint / MINIMAP_W);
    }

    for (sample = 0; sample < MINIMAP_LIDAR_SAMPLE_COUNT; sample++)
    {
        int16_t endpoint = s_lidarEndpoints[sample];
        uint8_t x;
        uint8_t y;
        uint8_t oldArea;
        uint8_t hits;
        float worldAngle;
        if (endpoint < 0) continue;
        x = (uint8_t)(endpoint % MINIMAP_W);
        y = (uint8_t)(endpoint / MINIMAP_W);
        oldArea = s_cells[y][x].flag;
        if (oldArea != MINIMAP_AREA_UNKNOWN && oldArea != MINIMAP_AREA_WALL)
        {
            s_lidarEvidence[endpoint] = 0;
            continue;
        }
        if ((s_cells[y][x].flags & MINIMAP_CELL_VISITED) && oldArea != MINIMAP_AREA_WALL)
        {
            s_lidarEvidence[endpoint] = 0;
            continue;
        }
        hits = (uint8_t)(s_lidarEvidence[endpoint] & 0x0F) + 1;
        if (hits > 4) hits = 4;
        s_lidarEvidence[endpoint] = 0x80 | hits;
        if (oldArea != MINIMAP_AREA_WALL && hits < MINIMAP_LIDAR_CONFIRMATIONS) continue;
        if (oldArea != MINIMAP_AREA_WALL)
        {
            s_cells[y][x].flag = MINIMAP_AREA_WALL;
            s_status.wallCells++;
        }
        worldAngle = baseHeading + sample * 2;
        if (worldAngle >= 360.0f) worldAngle -= 360.0f;
        s_headings[y][x] = (int16_t)(worldAngle + 0.5f);
        if (s_headings[y][x] >= 360) s_headings[y][x] = 0;
        s_status.lidarHits++;
    }

    for (cell = 0; cell < MINIMAP_CELL_COUNT; cell++)
    {
        uint8_t evidence = s_lidarEvidence[cell];
        if (evidence & 0x80)
        {
            s_lidarEvidence[cell] = evidence & 0x7F;
        }
        else if (evidence & 0x0F)
        {
            uint8_t age = (evidence >> 4) & 0x07;
            if (age >= 2) s_lidarEvidence[cell] = 0;
            else s_lidarEvidence[cell] = (evidence & 0x0F) | ((age + 1) << 4);
        }
    }
}

MiniMapCell_TypeDef MiniMapStore_GetCell(uint8_t x, uint8_t y)
{
    MiniMapCell_TypeDef empty = {0, 0};
    if (!MiniMapStore_GetActive() || x >= MINIMAP_W || y >= MINIMAP_H) return empty;
    return s_cells[y][x];
}

int16_t MiniMapStore_GetHeading(uint8_t x, uint8_t y)
{
    if (!MiniMapStore_GetActive() || x >= MINIMAP_W || y >= MINIMAP_H) return MINIMAP_HEADING_INVALID;
    return s_headings[y][x];
}

uint8_t MiniMapStore_AddRoute(uint16_t from, uint16_t to,
                              int16_t fromXCm, int16_t fromYCm,
                              int16_t toXCm, int16_t toYCm,
                              uint16_t distanceCm, uint8_t bidirectional)
{
    MiniMapRoute_TypeDef *route;
    if (s_routeCount >= MINIMAP_MAX_ROUTES || from == to ||
        !MiniMapStore_GetMap(from) || !MiniMapStore_GetMap(to)) return 0;
    route = &s_routes[s_routeCount++];
    route->from = from;
    route->to = to;
    route->fromXCm = fromXCm;
    route->fromYCm = fromYCm;
    route->toXCm = toXCm;
    route->toYCm = toYCm;
    route->distanceCm = distanceCm ? distanceCm : MiniMapStore_Distance(fromXCm, fromYCm, toXCm, toYCm);
    route->bidirectional = bidirectional ? 1 : 0;
    MiniMapStore_RebuildLinks();
    return 1;
}

uint16_t MiniMapStore_GetRouteCount(void) { return s_routeCount; }

const MiniMapRoute_TypeDef *MiniMapStore_GetRoute(uint16_t index)
{
    return index < s_routeCount ? &s_routes[index] : 0;
}

uint8_t MiniMapStore_PlanMaps(uint16_t start, uint16_t goal, MiniMapPath_TypeDef *path)
{
    uint32_t fScore[MINIMAP_MAX_MAPS];
    uint16_t cost[MINIMAP_MAX_MAPS];
    int16_t previous[MINIMAP_MAX_MAPS];
    uint8_t closed[MINIMAP_MAX_MAPS];
    uint16_t reverse[MINIMAP_MAX_MAP_PATH];
    int startIndex = MiniMapStore_Index(start);
    int goalIndex = MiniMapStore_Index(goal);
    uint16_t i;
    uint16_t n;
    if (!path || startIndex < 0 || goalIndex < 0) return 0;
    path->count = 0;
    path->lengthCm = 0;
    for (i = 0; i < s_mapCount; i++)
    {
        cost[i] = 65535;
        fScore[i] = 0xFFFFFFFFUL;
        previous[i] = -1;
        closed[i] = 0;
    }
    cost[startIndex] = 0;
    fScore[startIndex] = MiniMapStore_MapHeuristic(start, goal);
    for (n = 0; n < s_mapCount; n++)
    {
        uint16_t u = MINIMAP_INVALID_ID;
        uint16_t r;
        for (i = 0; i < s_mapCount; i++)
            if (!closed[i] && fScore[i] != 0xFFFFFFFFUL &&
                (u == MINIMAP_INVALID_ID || fScore[i] < fScore[u])) u = i;
        if (u == MINIMAP_INVALID_ID) return 0;
        if (u == goalIndex) break;
        closed[u] = 1;
        for (r = 0; r < s_routeCount; r++)
        {
            MiniMapRoute_TypeDef *route = &s_routes[r];
            uint16_t from = s_maps[u].info.id;
            uint16_t other;
            int v;
            uint32_t next;
            if (route->from == from) other = route->to;
            else if (route->bidirectional && route->to == from) other = route->from;
            else continue;
            v = MiniMapStore_Index(other);
            if (v < 0 || closed[v]) continue;
            next = (uint32_t)cost[u] + route->distanceCm;
            if (next < cost[v])
            {
                cost[v] = (uint16_t)next;
                previous[v] = (int16_t)u;
                fScore[v] = next + MiniMapStore_MapHeuristic(other, goal);
            }
        }
    }
    if (cost[goalIndex] == 65535) return 0;
    n = 0;
    i = (uint16_t)goalIndex;
    while (i != startIndex)
    {
        if (n >= MINIMAP_MAX_MAP_PATH || previous[i] < 0) return 0;
        reverse[n++] = s_maps[i].info.id;
        i = (uint16_t)previous[i];
    }
    if (n >= MINIMAP_MAX_MAP_PATH) return 0;
    reverse[n++] = start;
    for (i = 0; i < n; i++) path->ids[i] = reverse[n - 1 - i];
    path->count = n;
    path->lengthCm = cost[goalIndex];
    return 1;
}

uint8_t MiniMapStore_PlanGrid(uint8_t startX, uint8_t startY,
                              uint8_t goalX, uint8_t goalY, MiniMapGridPath_TypeDef *path)
{
    uint16_t start;
    uint16_t goal;
    uint16_t reverse[MINIMAP_MAX_GRID_PATH];
    uint16_t i;
    uint16_t count = 0;
    if (!path || !MiniMapStore_GetActive() || startX >= MINIMAP_W || startY >= MINIMAP_H ||
        goalX >= MINIMAP_W || goalY >= MINIMAP_H) return 0;
    path->count = 0;
    path->lengthCm = 0;
    start = (uint16_t)(startY * MINIMAP_W + startX);
    goal = (uint16_t)(goalY * MINIMAP_W + goalX);
    if (s_cells[0][start].flag == MINIMAP_AREA_WALL || s_cells[0][goal].flag == MINIMAP_AREA_WALL) return 0;
    for (i = 0; i < MINIMAP_CELL_COUNT; i++)
    {
        s_gridCost[i] = 65535;
        s_gridPrevious[i] = MINIMAP_INVALID_ID;
        s_gridState[i] = 0;
    }
    s_gridCost[start] = 0;
    s_gridState[start] = 1;
    for (;;)
    {
        uint16_t current = MINIMAP_INVALID_ID;
        uint32_t best = 0xFFFFFFFFUL;
        uint8_t x;
        uint8_t y;
        uint8_t d;
        for (i = 0; i < MINIMAP_CELL_COUNT; i++)
        {
            uint32_t score;
            if (s_gridState[i] != 1) continue;
            x = (uint8_t)(i % MINIMAP_W);
            y = (uint8_t)(i / MINIMAP_W);
            score = s_gridCost[i] + MINIMAP_CELL_CM *
                    (abs((int)x - goalX) + abs((int)y - goalY));
            if (score < best) { best = score; current = i; }
        }
        if (current == MINIMAP_INVALID_ID) return 0;
        if (current == goal) break;
        s_gridState[current] = 2;
        x = (uint8_t)(current % MINIMAP_W);
        y = (uint8_t)(current / MINIMAP_W);
        for (d = 0; d < 4; d++)
        {
            static const int8_t dx[4] = {0, 1, 0, -1};
            static const int8_t dy[4] = {1, 0, -1, 0};
            int nx = x + dx[d];
            int ny = y + dy[d];
            uint16_t next;
            uint16_t newCost;
            if (nx < 0 || ny < 0 || nx >= MINIMAP_W || ny >= MINIMAP_H) continue;
            next = (uint16_t)(ny * MINIMAP_W + nx);
            if (s_gridState[next] == 2 || s_cells[0][next].flag == MINIMAP_AREA_WALL) continue;
            newCost = (uint16_t)(s_gridCost[current] + MINIMAP_CELL_CM);
            if (newCost < s_gridCost[next])
            {
                s_gridCost[next] = newCost;
                s_gridPrevious[next] = current;
                s_gridState[next] = 1;
            }
        }
    }
    i = goal;
    for (;;)
    {
        if (count >= MINIMAP_MAX_GRID_PATH) return 0;
        reverse[count++] = i;
        if (i == start) break;
        i = s_gridPrevious[i];
        if (i == MINIMAP_INVALID_ID) return 0;
    }
    for (i = 0; i < count; i++)
    {
        uint16_t cell = reverse[count - 1 - i];
        path->x[i] = (uint8_t)(cell % MINIMAP_W);
        path->y[i] = (uint8_t)(cell / MINIMAP_W);
    }
    path->count = count;
    path->lengthCm = s_gridCost[goal];
    return 1;
}

static uint8_t MiniMapStore_WriteHeader(FIL *file, uint16_t kind, uint16_t count,
                                        uint16_t routeCount, uint32_t crc)
{
    MiniMapFileHeader_TypeDef header;
    UINT written;
    header.magic = MINIMAP_FILE_MAGIC;
    header.version = MINIMAP_FILE_VERSION;
    header.kind = kind;
    header.count = count;
    header.routeCount = routeCount;
    header.crc = crc ^ 0xFFFFFFFFUL;
    if (f_lseek(file, 0) != FR_OK) return 0;
    return f_write(file, &header, sizeof(header), &written) == FR_OK && written == sizeof(header);
}

static uint8_t MiniMapStore_ReadHeader(FIL *file, MiniMapFileHeader_TypeDef *header,
                                       uint16_t kind, uint16_t maxCount, uint16_t maxRoutes)
{
    UINT read;
    return f_read(file, header, sizeof(*header), &read) == FR_OK && read == sizeof(*header) &&
           header->magic == MINIMAP_FILE_MAGIC && header->version == MINIMAP_FILE_VERSION &&
           header->kind == kind && header->count <= maxCount && header->routeCount <= maxRoutes;
}

uint8_t MiniMapStore_SaveActive(char *path)
{
    MiniMapTile_TypeDef *active = MiniMapStore_GetActive();
    MiniMapFileHeader_TypeDef header;
    FIL file;
    UINT written;
    FRESULT fr;
    uint32_t crc = 0xFFFFFFFFUL;
    int index;
    uint8_t openMode;
    if (!active || !path) return 0;
    index = MiniMapStore_Index(active->info.id);
    active->info.centerXCm = (int16_t)s_status.xCm;
    active->info.centerYCm = (int16_t)s_status.yCm;
    active->info.heading = (int16_t)(s_status.heading + 0.5f);
    f_mkdir(s_mapDirectory);
    openMode = (index >= 0 && s_saved[index]) ? FA_CREATE_ALWAYS : FA_CREATE_NEW;
    fr = f_open(&file, path, openMode | FA_WRITE);
    s_lastIoResult = (uint8_t)fr;
    if (fr != FR_OK) return 0;
    memset(&header, 0, sizeof(header));
    if (f_write(&file, &header, sizeof(header), &written) != FR_OK || written != sizeof(header)) goto fail;
    crc = MiniMapStore_Crc(crc, &active->info, sizeof(active->info));
    crc = MiniMapStore_Crc(crc, s_cells, sizeof(s_cells));
    crc = MiniMapStore_Crc(crc, s_headings, sizeof(s_headings));
    if (f_write(&file, &active->info, sizeof(active->info), &written) != FR_OK || written != sizeof(active->info) ||
        f_write(&file, s_cells, sizeof(s_cells), &written) != FR_OK || written != sizeof(s_cells) ||
        f_write(&file, s_headings, sizeof(s_headings), &written) != FR_OK || written != sizeof(s_headings)) goto fail;
    if (!MiniMapStore_WriteHeader(&file, MINIMAP_FILE_TILE, 1, 0, crc)) goto fail;
    fr = f_close(&file);
    s_lastIoResult = (uint8_t)fr;
    if (fr == FR_OK && index >= 0) s_saved[index] = 1;
    if (fr == FR_OK) s_status.crossError = FR_OK;
    return fr == FR_OK;
fail:
    f_close(&file);
    s_lastIoResult = FR_DISK_ERR;
    return 0;
}

static uint8_t MiniMapStore_SaveActiveUnique(void)
{
    MiniMapTile_TypeDef *active = MiniMapStore_GetActive();
    char path[48];
    uint8_t attempt;
    if (!active)
    {
        s_lastIoResult = FR_NO_FILE;
        return 0;
    }
    for (attempt = 0; attempt < 32; attempt++)
    {
        snprintf(path, sizeof(path), "%s/%s", s_mapDirectory, active->info.fileName);
        if (MiniMapStore_SaveActive(path)) return 1;
        if (s_lastIoResult != FR_EXIST) return 0;
        MiniMapStore_MakeActiveFileNameUnique();
    }
    return 0;
}

uint8_t MiniMapStore_LoadActive(uint16_t id, char *path)
{
    MiniMapInfo_TypeDef info;
    MiniMapFileHeader_TypeDef header;
    MiniMapTile_TypeDef *map = MiniMapStore_GetMap(id);
    FIL file;
    UINT read;
    FRESULT fr;
    uint32_t crc = 0xFFFFFFFFUL;
    if (!path)
    {
        s_lastIoResult = FR_NO_FILE;
        return 0;
    }
    fr = f_open(&file, path, FA_READ);
    s_lastIoResult = (uint8_t)fr;
    if (fr != FR_OK) return 0;
    if (!MiniMapStore_ReadHeader(&file, &header, MINIMAP_FILE_TILE, 1, 0) || header.count != 1) goto fail;
    if (f_read(&file, &info, sizeof(info), &read) != FR_OK || read != sizeof(info) || info.id != id) goto fail;
    crc = MiniMapStore_Crc(crc, &info, sizeof(info));
    if (f_read(&file, s_cells, sizeof(s_cells), &read) != FR_OK || read != sizeof(s_cells)) goto fail;
    crc = MiniMapStore_Crc(crc, s_cells, sizeof(s_cells));
    if (f_read(&file, s_headings, sizeof(s_headings), &read) != FR_OK || read != sizeof(s_headings)) goto fail;
    crc = MiniMapStore_Crc(crc, s_headings, sizeof(s_headings));
    f_close(&file);
    if ((crc ^ 0xFFFFFFFFUL) != header.crc)
    {
        s_lastIoResult = FR_DISK_ERR;
        return 0;
    }
    if (!map)
    {
        if (s_mapCount >= MINIMAP_MAX_MAPS) return 0;
        map = &s_maps[s_mapCount++];
        memset(map, 0, sizeof(*map));
    }
    map->info = info;
    if (info.id >= s_nextId) s_nextId = (uint16_t)(info.id + 1);
    {
        MiniMapTile_TypeDef *previous = MiniMapStore_GetActive();
        if (previous && previous != map)
        {
            previous->data = 0;
            previous->headingData = 0;
        }
    }
    s_activeId = id;
    s_saved[MiniMapStore_Index(id)] = 1;
    s_status.xCm = info.centerXCm;
    s_status.yCm = info.centerYCm;
    s_status.heading = info.heading == MINIMAP_HEADING_INVALID ? 0.0f : info.heading;
    s_status.visitedCells = 0;
    s_status.wallCells = 0;
    s_status.lidarHits = 0;
    s_status.lidarDropped = 0;
    memset(s_lidarEvidence, 0, sizeof(s_lidarEvidence));
    {
        uint16_t cell;
        for (cell = 0; cell < MINIMAP_CELL_COUNT; cell++)
        {
            if (s_cells[0][cell].flags & MINIMAP_CELL_VISITED) s_status.visitedCells++;
            if (s_cells[0][cell].flag == MINIMAP_AREA_WALL) s_status.wallCells++;
        }
    }
    s_status.recordOk = 1;
    s_status.revision++;
    map->data = &s_cells[0][0];
    map->headingData = &s_headings[0][0];
    s_lastIoResult = FR_OK;
    return 1;
fail:
    f_close(&file);
    s_lastIoResult = FR_DISK_ERR;
    return 0;
}

uint8_t MiniMapStore_SaveCatalog(char *path)
{
    MiniMapFileHeader_TypeDef header;
    FIL file;
    UINT written;
    uint16_t i;
    uint32_t crc = 0xFFFFFFFFUL;
    if (!path) return 0;
    f_mkdir(s_mapDirectory);
    if (f_open(&file, path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) return 0;
    memset(&header, 0, sizeof(header));
    if (f_write(&file, &header, sizeof(header), &written) != FR_OK || written != sizeof(header)) goto fail;
    for (i = 0; i < s_mapCount; i++)
    {
        crc = MiniMapStore_Crc(crc, &s_maps[i].info, sizeof(MiniMapInfo_TypeDef));
        if (f_write(&file, &s_maps[i].info, sizeof(MiniMapInfo_TypeDef), &written) != FR_OK ||
            written != sizeof(MiniMapInfo_TypeDef)) goto fail;
    }
    for (i = 0; i < s_routeCount; i++)
    {
        crc = MiniMapStore_Crc(crc, &s_routes[i], sizeof(MiniMapRoute_TypeDef));
        if (f_write(&file, &s_routes[i], sizeof(MiniMapRoute_TypeDef), &written) != FR_OK ||
            written != sizeof(MiniMapRoute_TypeDef)) goto fail;
    }
    if (!MiniMapStore_WriteHeader(&file, MINIMAP_FILE_CATALOG, s_mapCount, s_routeCount, crc)) goto fail;
    return f_close(&file) == FR_OK;
fail:
    f_close(&file);
    return 0;
}

void MiniMapStore_ServiceCross(void)
{
    static const int8_t stepX[4] = {0, 1, 0, -1};
    static const int8_t stepY[4] = {1, 0, -1, 0};
    MiniMapTile_TypeDef *oldMap;
    MiniMapTile_TypeDef *nextMap;
    uint16_t oldId;
    uint16_t nextId;
    uint8_t direction;
    int16_t oldX;
    int16_t oldY;
    int16_t newX;
    int16_t newY;
    float heading;
    char oldPath[48];
    char nextPath[48];
    char catalogPath[64];

    if (!s_status.crossPending) return;
    oldMap = MiniMapStore_GetActive();
    if (!oldMap)
    {
        s_status.crossPending = 0;
        return;
    }

    direction = s_status.crossDirection & 3u;
    oldId = oldMap->info.id;
    oldX = (int16_t)s_status.xCm;
    oldY = (int16_t)s_status.yCm;
    heading = s_status.heading;
    newX = (int16_t)(oldX - stepX[direction] * MINIMAP_W * MINIMAP_CELL_CM);
    newY = (int16_t)(oldY - stepY[direction] * MINIMAP_H * MINIMAP_CELL_CM);
    s_status.ioBusy = 1;
    s_status.recordOk = 0;
    s_status.pauseReason = MINIMAP_RECORD_CROSS_BUSY;

    snprintf(catalogPath, sizeof(catalogPath), "%s/CATALOG.BIN", s_mapDirectory);
    if (!MiniMapStore_SaveActiveUnique()) goto fail;
    snprintf(oldPath, sizeof(oldPath), "%s/%s", s_mapDirectory, oldMap->info.fileName);
    nextMap = *MiniMapStore_Link(oldMap, direction);
    if (nextMap)
    {
        nextId = nextMap->info.id;
        snprintf(nextPath, sizeof(nextPath), "%s/%s", s_mapDirectory, nextMap->info.fileName);
        if (!MiniMapStore_LoadActive(nextId, nextPath))
        {
            MiniMapStore_LoadActive(oldId, oldPath);
            goto fail;
        }
    }
    else
    {
        nextMap = MiniMapStore_CreateMap("", "",
                                        (int16_t)(oldMap->info.sign[0] + stepX[direction]),
                                        (int16_t)(oldMap->info.sign[1] + stepY[direction]));
        if (!nextMap)
        {
            s_lastIoResult = FR_NO_FILE;
            goto fail;
        }
        nextId = nextMap->info.id;
        MiniMapStore_SelectMap(nextId);
        MiniMapStore_AddRoute(oldId, nextId, oldX, oldY, newX, newY,
                              MINIMAP_ROUTE_DIST_CM, 1);
    }

    s_status.crossPending = 0;
    s_crossBlocked = 0;
    MiniMapStore_SetPose(newX, newY, heading);
    MiniMapStore_RecordPositionCm(newX, newY, (int16_t)heading);
    if (!MiniMapStore_SaveActiveUnique())
    {
        s_status.crossError = s_lastIoResult;
    }
    else if (!MiniMapStore_SaveCatalog(catalogPath))
    {
        s_lastIoResult = FR_DISK_ERR;
        s_status.crossError = FR_DISK_ERR;
    }
    else
    {
        s_status.crossError = FR_OK;
    }
    if (!s_status.crossPending)
    {
        s_status.pauseReason = s_status.crossError == FR_OK ? MINIMAP_RECORD_NONE : MINIMAP_RECORD_CROSS_ERROR;
        s_status.recordOk = s_status.crossError == FR_OK;
    }
    s_status.ioBusy = 0;
    return;

fail:
    s_status.crossPending = 0;
    s_crossBlocked = 1;
    s_status.recordOk = 0;
    s_status.pauseReason = MINIMAP_RECORD_CROSS_ERROR;
    if (s_lastIoResult == FR_OK) s_lastIoResult = FR_DISK_ERR;
    s_status.crossError = s_lastIoResult;
    oldMap = MiniMapStore_GetMap(oldId);
    if (oldMap && MiniMapStore_GetActive() == oldMap)
        MiniMapStore_SetPose(oldX, oldY, heading);
    s_status.ioBusy = 0;
}

uint8_t MiniMapStore_LoadCatalog(char *path)
{
    MiniMapFileHeader_TypeDef header;
    FIL file;
    UINT read;
    uint16_t i;
    uint32_t crc = 0xFFFFFFFFUL;
    if (!path || f_open(&file, path, FA_READ) != FR_OK) return 0;
    if (!MiniMapStore_ReadHeader(&file, &header, MINIMAP_FILE_CATALOG,
                                 MINIMAP_MAX_MAPS, MINIMAP_MAX_ROUTES)) goto fail;
    MiniMapStore_Init();
    for (i = 0; i < header.count; i++)
    {
        if (f_read(&file, &s_maps[i].info, sizeof(MiniMapInfo_TypeDef), &read) != FR_OK ||
            read != sizeof(MiniMapInfo_TypeDef)) goto fail_init;
        crc = MiniMapStore_Crc(crc, &s_maps[i].info, sizeof(MiniMapInfo_TypeDef));
        if (s_maps[i].info.id >= s_nextId) s_nextId = (uint16_t)(s_maps[i].info.id + 1);
    }
    for (i = 0; i < header.routeCount; i++)
    {
        if (f_read(&file, &s_routes[i], sizeof(MiniMapRoute_TypeDef), &read) != FR_OK ||
            read != sizeof(MiniMapRoute_TypeDef)) goto fail_init;
        crc = MiniMapStore_Crc(crc, &s_routes[i], sizeof(MiniMapRoute_TypeDef));
    }
    f_close(&file);
    if ((crc ^ 0xFFFFFFFFUL) != header.crc) { MiniMapStore_Init(); return 0; }
    s_mapCount = header.count;
    s_routeCount = header.routeCount;
    for (i = 0; i < s_mapCount; i++) s_saved[i] = 1;
    MiniMapStore_RebuildLinks();
    if (s_mapCount) MiniMapStore_SelectMap(s_maps[0].info.id);
    return 1;
fail_init:
    MiniMapStore_Init();
fail:
    f_close(&file);
    return 0;
}
