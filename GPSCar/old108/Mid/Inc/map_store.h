#ifndef __MAP_STORE_H
#define __MAP_STORE_H

#include "stm32f4xx.h"

#define MINIMAP_W                    32
#define MINIMAP_H                    32
#define MINIMAP_CELL_CM              5
#define MINIMAP_ROUTE_DIST_CM          256	/* 跨图通道的默认距离(A*费用), 用户指定为2.56米 */
#define MINIMAP_ENCODER_TICKS_PER_CM 60.0f
#define MINIMAP_SLIP_MIN_TOTAL_TICKS 12.0f
#define MINIMAP_SLIP_MIN_RESIDUAL_TICKS 6.0f
#define MINIMAP_SLIP_RESIDUAL_RATIO 0.50f
#define MINIMAP_CELL_COUNT           (MINIMAP_W * MINIMAP_H)
#define MINIMAP_MAX_MAPS             32
#define MINIMAP_MAX_ROUTES           128
#define MINIMAP_MAX_MAP_PATH         32
#define MINIMAP_MAX_GRID_PATH        128
#define MINIMAP_NAME_SIZE            12
#define MINIMAP_FILE_NAME_SIZE       20
#define MINIMAP_INVALID_ID           0xFFFF
#define MINIMAP_HEADING_INVALID      ((int16_t)0x8000)

#define MINIMAP_CELL_VISITED         0x01

typedef enum
{
    MINIMAP_AREA_UNKNOWN = 0,
    MINIMAP_AREA_VERIFIED = 1,
    MINIMAP_AREA_SAFE = 2,
    MINIMAP_AREA_WALL = 3,
    MINIMAP_AREA_TASK = 8
} MiniMapArea_TypeDef;

typedef enum
{
    MINIMAP_RECORD_NONE = 0,
    MINIMAP_RECORD_SLIP,
    MINIMAP_RECORD_OUTSIDE,
    MINIMAP_RECORD_CROSS_BUSY,
    MINIMAP_RECORD_CROSS_ERROR
} MiniMapRecordPause_TypeDef;

typedef struct
{
    uint8_t flag;
    uint8_t flags;
} MiniMapCell_TypeDef;

typedef struct
{
    uint16_t id;
    char name[MINIMAP_NAME_SIZE];
    char fileName[MINIMAP_FILE_NAME_SIZE];
    int16_t sign[2];
    int16_t centerXCm;
    int16_t centerYCm;
    int32_t centerLatE7;
    int32_t centerLonE7;
    int16_t heading;
    uint16_t ultrasonic[3];
} MiniMapInfo_TypeDef;

typedef struct MiniMapTile
{
    MiniMapInfo_TypeDef info;
    MiniMapCell_TypeDef *data;
    int16_t *headingData;
    struct MiniMapTile *S;
    struct MiniMapTile *N;
    struct MiniMapTile *W;
    struct MiniMapTile *E;
} MiniMapTile_TypeDef;

typedef struct
{
    uint16_t from;
    uint16_t to;
    int16_t fromXCm;
    int16_t fromYCm;
    int16_t toXCm;
    int16_t toYCm;
    uint16_t distanceCm;
    uint8_t bidirectional;
} MiniMapRoute_TypeDef;

typedef struct
{
    uint16_t ids[MINIMAP_MAX_MAP_PATH];
    uint16_t count;
    uint32_t lengthCm;
} MiniMapPath_TypeDef;

typedef struct
{
    uint8_t x[MINIMAP_MAX_GRID_PATH];
    uint8_t y[MINIMAP_MAX_GRID_PATH];
    uint16_t count;
    uint32_t lengthCm;
} MiniMapGridPath_TypeDef;

typedef struct
{
    float xCm;
    float yCm;
    float heading;
    uint16_t visitedCells;
    uint16_t wallCells;
    uint16_t revision;
    uint32_t lidarHits;
    uint32_t lidarDropped;
    uint8_t recordOk;
    uint8_t ioBusy;
    uint8_t pauseReason;
    uint8_t crossPending;
    uint8_t crossDirection;
    uint8_t crossError;
} MiniMapStatus_TypeDef;

void MiniMapStore_Init(void);
uint16_t MiniMapStore_GetCount(void);
const MiniMapStatus_TypeDef *MiniMapStore_GetStatus(void);
void MiniMapStore_SetPose(float xCm, float yCm, float heading);
void MiniMapStore_SetIoBusy(uint8_t busy);
void MiniMapStore_SetMapDirectory(const char *path);
const char *MiniMapStore_GetMapDirectory(void);
void MiniMapStore_PauseRecording(uint8_t reason);
void MiniMapStore_RetryCross(void);
uint8_t MiniMapStore_GetLastIoResult(void);
void MiniMapStore_MakeActiveFileNameUnique(void);
MiniMapTile_TypeDef *MiniMapStore_GetMap(uint16_t id);
MiniMapTile_TypeDef *MiniMapStore_GetActive(void);
MiniMapTile_TypeDef *MiniMapStore_GetByIndex(uint16_t index);
MiniMapTile_TypeDef *MiniMapStore_CreateMap(const char *name, const char *fileName,
                                            int16_t signX, int16_t signY);
uint8_t MiniMapStore_DeleteMap(uint16_t id);
uint8_t MiniMapStore_SelectMap(uint16_t id);
uint8_t MiniMapStore_SetObservation(uint16_t id, int16_t centerXCm, int16_t centerYCm,
                                    int32_t centerLatE7, int32_t centerLonE7, int16_t heading,
                                    uint16_t front, uint16_t left, uint16_t right);

void MiniMapStore_ClearCells(void);
uint8_t MiniMapStore_SetCell(uint8_t x, uint8_t y, uint8_t area, uint8_t visited, int16_t heading);
uint8_t MiniMapStore_RecordCell(uint8_t x, uint8_t y, int16_t heading);
uint8_t MiniMapStore_RecordPositionCm(int16_t xCm, int16_t yCm, int16_t heading);
void MiniMapStore_RecordLidar(const uint16_t *distanceMm);
MiniMapCell_TypeDef MiniMapStore_GetCell(uint8_t x, uint8_t y);
int16_t MiniMapStore_GetHeading(uint8_t x, uint8_t y);

uint8_t MiniMapStore_AddRoute(uint16_t from, uint16_t to,
                              int16_t fromXCm, int16_t fromYCm,
                              int16_t toXCm, int16_t toYCm,
                              uint16_t distanceCm, uint8_t bidirectional);
uint16_t MiniMapStore_GetRouteCount(void);
const MiniMapRoute_TypeDef *MiniMapStore_GetRoute(uint16_t index);
uint8_t MiniMapStore_PlanMaps(uint16_t start, uint16_t goal, MiniMapPath_TypeDef *path);
uint8_t MiniMapStore_PlanGrid(uint8_t startX, uint8_t startY,
                              uint8_t goalX, uint8_t goalY, MiniMapGridPath_TypeDef *path);

uint8_t MiniMapStore_SaveActive(char *path);
uint8_t MiniMapStore_LoadActive(uint16_t id, char *path);
uint8_t MiniMapStore_SaveCatalog(char *path);
uint8_t MiniMapStore_LoadCatalog(char *path);
void MiniMapStore_ServiceCross(void);

#endif
