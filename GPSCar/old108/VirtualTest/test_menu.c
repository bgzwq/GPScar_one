#include <stdio.h>
#include <string.h>
#include "ui_stubs.h"
#include "bluetooth.h"

FONT ASCII_Font12, ASCII_Font16, ASCII_Font20;
WorkMode_TypeDef g_mode = MODE_IDLE;
int16_t g_speed = 30;
uint8_t g_mpuOK = 1, g_basket = 3;
float g_distFixed = 80, g_distRadar = 100, g_servoAngle = 90;
MPU6050_DataTypeDef g_mpu = {0.1f, -0.2f, 9.8f, 0.2f, -0.3f, 0.4f, 25.0f};
static char drawn[512][80];
static int drawCount, clearCount, failed;
static int rectCount, fillCount, lineCount, circleCount, pointCount;
static uint8_t keyEvent, keyId;
#define CHECK(c) do { if (c) printf("PASS %s\n", #c); else { printf("FAIL %d %s\n", __LINE__, #c); failed++; } } while (0)
void LCD_ShowNumMode(int m) {(void)m;}
void LCD_SetBackColor(uint32_t c) {(void)c;}
void LCD_Clear(void) {clearCount++;}
void LCD_SetAsciiFont(pFONT *f) {(void)f;}
void LCD_SetColor(uint32_t c) {(void)c;}
void LCD_DisplayString(uint16_t x, uint16_t y, char *s) {(void)x;(void)y;if(drawCount<512){strncpy(drawn[drawCount],s,79);drawn[drawCount][79]=0;}drawCount++;}
void LCD_DisplayNumber(uint16_t x,uint16_t y,int32_t n,uint8_t l){char b[32];(void)x;(void)y;(void)l;snprintf(b,sizeof(b),"%ld",(long)n);LCD_DisplayString(0,0,b);}
void LCD_DisplayDecimals(uint16_t x,uint16_t y,double n,uint8_t l,uint8_t d){char b[32];(void)x;(void)y;(void)l;(void)d;snprintf(b,sizeof(b),"%.2f",n);LCD_DisplayString(0,0,b);}
void LCD_ClearRect(uint16_t x,uint16_t y,uint16_t w,uint16_t h){(void)x;(void)y;(void)w;(void)h;}
void LCD_DrawPoint(uint16_t x,uint16_t y,uint32_t c){(void)x;(void)y;(void)c;pointCount++;}
void LCD_DrawLine(uint16_t x,uint16_t y,uint16_t x2,uint16_t y2){(void)x;(void)y;(void)x2;(void)y2;lineCount++;}
void LCD_DrawLine_H(uint16_t x,uint16_t y,uint16_t w){(void)x;(void)y;(void)w;lineCount++;}
void LCD_DrawLine_V(uint16_t x,uint16_t y,uint16_t h){(void)x;(void)y;(void)h;lineCount++;}
void LCD_DrawRect(uint16_t x,uint16_t y,uint16_t w,uint16_t h){(void)x;(void)y;(void)w;(void)h;rectCount++;}
void LCD_FillRect(uint16_t x,uint16_t y,uint16_t w,uint16_t h){(void)x;(void)y;(void)w;(void)h;fillCount++;}
void LCD_DrawCircle(uint16_t x,uint16_t y,uint16_t r){(void)x;(void)y;(void)r;circleCount++;}
void LCD_FillCircle(uint16_t x,uint16_t y,uint16_t r){(void)x;(void)y;(void)r;circleCount++;fillCount++;}
static int shown(const char *s){int i;for(i=0;i<drawCount&&i<512;i++)if(strstr(drawn[i],s))return 1;return 0;}
static void Press(uint8_t key){keyEvent=CAR_KEY_EVENT_PRESS;keyId=key;Menu_KeyProcess();}
static void LongPress(uint8_t key){keyEvent=CAR_KEY_EVENT_LONG;keyId=key;Menu_KeyProcess();}
void Delay_ms(uint32_t n){(void)n;}
uint32_t Get_Ms(void){return 1000;}
void Buzzer_Beep(uint32_t a,uint32_t b){(void)a;(void)b;}
void Buzzer_BeepAsync(uint32_t a,uint32_t b){(void)a;(void)b;}
void CarKey_Poll(void){}
uint8_t CarKey_GetEvent(uint8_t *k){uint8_t e=keyEvent;if(e&&k)*k=keyId;keyEvent=0;return e;}
uint8_t CarKey_GetState(uint8_t k){(void)k;return 0;}
uint8_t CarLED_Get(uint8_t k){(void)k;return 0;}
int GPIO_ReadOutputDataBit(GPIO_TypeDef*p,uint16_t n){(void)p;(void)n;return 0;}
int GPIO_ReadInputDataBit(GPIO_TypeDef*p,uint16_t n){(void)p;(void)n;return 0;}
int16_t Car_GetTarget(uint8_t i){(void)i;return 30;}
int16_t Car_GetSpeed(uint8_t i){(void)i;return 28;}
uint8_t Car_IsRunning(void){return 0;}
int16_t Motor_GetPwm(uint8_t i){(void)i;return 480;}
int32_t Encoder_GetTotal(uint8_t i){(void)i;return 123;}
int16_t Encoder_ReadDelta(uint8_t i){(void)i;return 1;}
void Encoder_ClearTotal(uint8_t i){(void)i;}
void Encoder_DiagDump(void){}
void Motor_SetSpeed(uint8_t i,int16_t s){(void)i;(void)s;}
void Motor_StopAll(void){}
void Motor_Stop(uint8_t i){(void)i;}
void Car_Stop(void){}
void Car_TestLock(uint8_t on){(void)on;}
void Car_PostPwm(uint8_t src,uint8_t id,int16_t pwm){(void)src;(void)id;(void)pwm;}
void Car_PostPwmAll(uint8_t src,int16_t pwm){(void)src;(void)pwm;}
void Car_PostBrake(uint8_t src){(void)src;}
uint8_t Car_GetActiveSrc(void){return CAR_SRC_TEST;}
void App_SwitchMode(void){g_mode=MODE_MANUAL;}
float SensorADC_GetVoltage(int c){(void)c;return 12.2f;}
uint16_t SensorADC_GetRaw(int c){(void)c;return 2048;}
static Location_DataTypeDef loc={25.0f,113.0f,1.0f,90,90,0,0,8,0};
static GPS_DataTypeDef gps={.valid=1,.fixQuality=5,.satellites=18,.hdop=0.6f,.latitude=22.6352057f,.longitude=114.090535f,.latE7=226352057,.lonE7=1140905350,.altitude=45.6f,.speedKmh=3.704f,.course=84.4f,.hour=12,.minute=35,.second=20,.day=23,.month=3,.year=2026};
Location_DataTypeDef *Location_GetData(void){return &loc;}
GPS_DataTypeDef *GPS_GetData(void){return &gps;}
const char *Location_GetSourceName(void){return "GPS ";}
uint8_t Location_IsCalibrated(void){return 1;}
float Location_GetAccBias(void){return 0;}
float Location_GetGyroBias(void){return 0;}
float Location_GetGyroNoise(void){return 0.1f;}
uint32_t GPS_GetRmcCount(void){return 20;}
uint32_t GPS_GetQueueDropped(void){return 0;}
uint32_t GPS_GetGgaCount(void){return 21;}
uint32_t GPS_GetChecksumErrors(void){return 1;}
const char *GPS_GetLastGGA(void){return "$GBGGA,123520,2238.1123,N,11405.4321,E,5,18,0.6,45.6,M,0.0,M,,*4F";}
const char *GPS_GetLastRMC(void){return "$GNRMC,123520,A,2238.1123,N,11405.4321,E,2.0,84.4,230326,,,A*60";}
const char *GPS_GetTalker(void){return "GB";}
uint32_t NavLog_GetCount(void){return 16;}
uint32_t NavLog_GetRejectCount(void){return 2;}
float NavLog_GetDistanceM(void){return 25.5f;}
const char *NavLog_GetStateName(void){return "OK  ";}
uint8_t NavLog_IsSdOk(void){return 1;}
static NavLog_Info_TypeDef navInfo={1,2048,1234,3456,4567,16,2,25.5f,0,0,0,0};
const NavLog_Info_TypeDef *NavLog_GetInfo(void){return &navInfo;}
void NavLog_RequestSaveMap(void){}
void NavLog_RequestSdInfo(void){}
void NavLog_Clear(void){navInfo.points=0;}
void NavLog_Sync(void){}
void MapView_ZoomOut(void){}
void MapView_ZoomIn(void){}
void MapView_NotifyCleared(void){}
void MapView_Refresh(uint8_t v){(void)v;}
uint8_t MapView_SaveToSd(void){return 1;}
const char *K230_GetStateName(void){return "ON  ";}
static K230_Status_TypeDef k230={.rxBytes=5,.txBytes=4,.rxFrames=0,.rxRemoteFrames=1};
K230_Status_TypeDef *K230_GetStatus(void){return &k230;}
uint8_t K230_CopyTrace(uint8_t tx,uint8_t*out,uint8_t cap)
{
    static const uint8_t rxData[5]={0xA5,0x80,0x80,0x00,0x5A};
    static const uint8_t txData[4]={0xAA,0x01,0x00,0xAB};
    const uint8_t *src=tx?txData:rxData;
    uint8_t n=tx?4:5,i;
    if(cap<n)n=cap;
    for(i=0;i<n;i++)out[i]=src[i];
    return n;
}
static BT_Status_TypeDef bt={.rxBytes=6,.txBytes=2};
BT_Status_TypeDef *BT_GetStatus(void){return &bt;}
uint8_t BT_CopyTrace(uint8_t tx,uint8_t*out,uint8_t cap)
{
    static const uint8_t rxData[6]={0xA5,0x03,0x80,0x80,0x00,0x5A};
    static const uint8_t txData[2]={'F','\n'};
    const uint8_t *src=tx?txData:rxData;
    uint8_t n=tx?2:6,i;
    if(cap<n)n=cap;
    for(i=0;i<n;i++)out[i]=src[i];
    return n;
}
static UARTHost_Status_TypeDef host={.rxLines=10,.rxCommands=4,.rxFrames=2,.txTelemetry=20,.wifi=1,.bluetooth=1,.voice=1,.lastCommand="start",.lastRx="{\"cmd\":\"start\"}",.lastTx="{\"t\":1000}"};
UARTHost_Status_TypeDef *UARTHost_GetStatus(void){return &host;}
static Lidar_DataTypeDef lidar={.nodes=360,.scans=2,.rpm=300,.motorPwm=650,.motorOn=1,.online=1};
Lidar_DataTypeDef *Lidar_GetData(void){return &lidar;}
uint16_t Lidar_GetMinDistance(uint16_t c,uint16_t w){(void)c;(void)w;return 800;}
void Lidar_SetMotorEnabled(uint8_t enabled){lidar.motorOn=enabled?1:0;}
void Lidar_SetMotorPwm(uint16_t pwm){lidar.motorPwm=pwm>1000?1000:pwm;}
void Lidar_AdjustMotorPwm(int16_t delta){int value=lidar.motorPwm+delta;if(value<0)value=0;if(value>1000)value=1000;lidar.motorPwm=(uint16_t)value;}
static HMC5883L_DataTypeDef hmc={.xuT=20.0f,.yuT=20.0f,.zuT=-40.0f,.heading=45.0f,.online=1,.samples=100};
HMC5883L_DataTypeDef *HMC5883L_GetData(void){return &hmc;}
uint8_t Estop_IsActive(void){return 0;}
uint8_t Estop_GetSource(void){return 0;}
uint32_t Estop_GetCount(void){return 0;}
uint16_t MapCollent_GetCount(void){return 4;}
uint16_t MiniMapStore_GetCount(void){return 4;}
uint16_t MiniMapStore_GetRouteCount(void){return 5;}
int map_write_SD(minimap*m,char*p){(void)m;(void)p;return 1;}
static LanyaCon_DataTypeDef joy={.x=128,.y=128,.frames=1};
LanyaCon_DataTypeDef *LanyaCon_GetData(void){return &joy;}
FRESULT f_stat(const char*p,FILINFO*i){(void)p;i->fsize=1234;return FR_OK;}
FRESULT f_getfree(const char*p,DWORD*c,FATFS**f){static FATFS fs={8};(void)p;*c=2048;*f=&fs;return FR_OK;}
size_t xPortGetFreeHeapSize(void){return 12000;}
size_t xPortGetMinimumEverFreeHeapSize(void){return 10000;}
uint32_t uxTaskGetStackHighWaterMark(void*t){(void)t;return 300;}

#include "../Mid/Src/menu.c"

uint8_t g_task_lxp = 1;
static SpecialTask_Status_TypeDef specialStatus;
uint8_t SpecialTask_GetCount(void){return 1;}
const char *SpecialTask_GetName(uint8_t id){return id==1?"BT route return":"Reserved";}
const char *SpecialTask_GetStateName(void){static const char *names[]={"IDLE","RECORD","RETURN","DONE","FULL"};return names[specialStatus.state];}
const SpecialTask_Status_TypeDef *SpecialTask_GetStatus(void){return &specialStatus;}
uint8_t SpecialTask_Select(uint8_t id){if(id<1||id>SpecialTask_GetCount())return 0;g_task_lxp=id;return 1;}
uint8_t SpecialTask_Start(uint8_t id){if(!SpecialTask_Select(id))return 0;specialStatus.active=1;specialStatus.taskId=id;specialStatus.state=TASK_STATE_RECORDING;return 1;}
uint8_t SpecialTask_OnBluetoothKey(uint8_t key){(void)key;return 0;}
void SpecialTask_Task(uint32_t now){(void)now;}
void SpecialTask_Stop(void){specialStatus.active=0;specialStatus.state=TASK_STATE_IDLE;}

int main(void)
{
    static const char *markers[PAGE_NUM]={"Smart Picking Car","M1 LF","A1","Front ultrasonic","Zero:","Samples:","RMC:","BD RAW","ESP32","Pts:","TRACK.CSV","KEY5=PA15","Heap free:","TASK 1"};
    int page, before, i;

    Menu_SplashScreen();
    CHECK(shown("Smart Car"));
    before=clearCount;
    drawCount=0;
    Menu_Refresh();
    CHECK(clearCount==before);
    CHECK(shown("Smart Picking Car")&&shown("READY"));
    CHECK(shown("DRIVE")&&shown("LIDAR")&&shown("MOTION")&&shown("MAP")&&shown("ESP32")&&shown("SYSTEM"));
    CHECK(!shown("SPECIAL"));
    CHECK(rectCount>=6&&fillCount>0&&lineCount>0&&circleCount>0);
    for(page=0;page<PAGE_NUM;page++)
    {
        s_page=(uint8_t)page;
        drawCount=0;
        before=drawCount;
        Menu_Refresh();
        CHECK(drawCount>before);
        CHECK(shown(markers[page]));
    }
    lidar.distanceMm[0]=1000;
    lidar.distanceMm[90]=500;
    s_page=PAGE_LIDAR;
    pointCount=0;
    Menu_Refresh();
    CHECK(pointCount>0);

    s_page=PAGE_HOME;
    s_homeSelection=0;
    s_homeOffset=0;
    Press(CAR_KEY4);
    CHECK(s_page==PAGE_MOTOR);
    Press(CAR_KEY5);
    CHECK(s_page==PAGE_HOME);
    s_homeSelection=1;
    Press(CAR_KEY4);
    CHECK(s_page==PAGE_LIDAR);
    before=lidar.motorPwm;
    LongPress(CAR_KEY2);
    CHECK(lidar.motorPwm==before+50);
    Press(CAR_KEY4);
    CHECK(lidar.motorOn==0);
    s_page=PAGE_SENSOR;
    Press(CAR_KEY5);
    CHECK(s_page==PAGE_LIDAR);
    s_page=PAGE_HMC;
    Press(CAR_KEY5);
    CHECK(s_page==PAGE_MPU);
    s_page=PAGE_GPS;
    Press(CAR_KEY2);
    CHECK(s_page==PAGE_BD);
    drawCount=0;
    Menu_Refresh();
    CHECK(shown("RTK FLOAT")&&shown("$GBGGA"));
    Press(CAR_KEY4);
    CHECK(s_bdSentence==1);
    drawCount=0;
    Menu_Refresh();
    CHECK(shown("$GNRMC"));
    Press(CAR_KEY5);
    CHECK(s_page==PAGE_MPU);
    s_page=PAGE_IO;
    Press(CAR_KEY5);
    CHECK(s_page==PAGE_TF);
    Press(CAR_KEY5);
    CHECK(s_page==PAGE_HOME);
    s_page=PAGE_GPS;
    LongPress(CAR_KEY5);
    CHECK(s_page==PAGE_HOME);

    s_homeSelection=4;
    Press(CAR_KEY4);
    CHECK(s_page==PAGE_COMM);
    drawCount=0;
    Menu_Refresh();
    CHECK(shown(host.lastRx)&&shown(host.lastTx));
    CHECK(shown("WiFi ON")&&shown("BT ON")&&shown("VOICE"));
    CHECK(shown("Byte RX:6 TX:2 Drop:0"));
    Press(CAR_KEY2);
    CHECK(s_commView==1);
    drawCount=0;
    Menu_Refresh();
    CHECK(shown("ESP DATA")&&shown("A5 03 80 80")&&shown("00 5A")&&shown("46 0A"));
    Press(CAR_KEY2);
    CHECK(s_commView==2);
    drawCount=0;
    Menu_Refresh();
    CHECK(shown("K230 DATA")&&shown("A5 80 80 00 5A")&&shown("AA 01 00 AB")&&shown("Joy X:128 Y:128 Key:0"));
    Press(CAR_KEY2);
    CHECK(s_commView==0);
    Press(CAR_KEY3);
    CHECK(g_mode==MODE_MANUAL);

    s_page=PAGE_HOME;
    s_homeSelection=0;
    s_homeOffset=0;
    for(i=0;i<HOME_VISIBLE;i++) Press(CAR_KEY2);
    CHECK(s_homeSelection==6&&s_homeOffset==1);
    drawCount=0;
    Menu_Refresh();
    CHECK(shown("SPECIAL")&&shown("2/2"));
    Press(CAR_KEY4);
    CHECK(s_page==PAGE_SPECIAL);
    Press(CAR_KEY4);
    CHECK(specialStatus.active&&specialStatus.state==TASK_STATE_RECORDING);
    Press(CAR_KEY5);
    CHECK(s_page==PAGE_HOME);
    for(i=0;i<MOTOR_NUM;i++) CHECK(strstr("LF LR RF RR", (const char *[]){"LF","LR","RF","RR"}[i])!=NULL);
    printf("MENU RESULT: %s (%d pages)\n",failed?"FAIL":"PASS",PAGE_NUM);
    return failed?1:0;
}
