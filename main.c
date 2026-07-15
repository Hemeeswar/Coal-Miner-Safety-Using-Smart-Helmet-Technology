/* USER1 CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : LoRa TX/RX + OLED + All Sensors RTOS
  *
  * SENSORS:
  *   BMP280  0x76  I2C1 PB8/PB9  — pressure + temperature
  *   HTS221  0x5F  I2C1 PB8/PB9  — temperature + humidity    (LRWAN_NS1)
  *   LPS22HB 0x5D  I2C1 PB8/PB9  — pressure                  (LRWAN_NS1)
  *   LSM6DS3 0x6A  I2C1 PB8/PB9  — accel + gyro              (LRWAN_NS1)
  *   LIS3MDL 0x1C  I2C1 PB8/PB9  — magnetometer              (LRWAN_NS1)
  *   MQ135   PA1   ADC            — air quality
  *   MQ4     PA4   ADC            — methane
  *   MQ7     PB0   ADC            — CO
  *   Vibration PA9 GPIO           — vibration
  *
  * NTC REMOVED as requested.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/* ================= HANDLES ================= */
SPI_HandleTypeDef  hspi1;
UART_HandleTypeDef huart2;
ADC_HandleTypeDef  hadc;
I2C_HandleTypeDef  hi2c1;

/* ================= LORA CONFIG ================= */
#define LORA_NSS_PORT GPIOB
#define LORA_NSS_PIN  GPIO_PIN_6
#define LORA_RST_PORT GPIOC
#define LORA_RST_PIN  GPIO_PIN_7
#define LORA_ANT_PORT GPIOC
#define LORA_ANT_PIN  GPIO_PIN_1

#define REG_FIFO                 0x00
#define REG_OP_MODE              0x01
#define REG_FRF_MSB              0x06
#define REG_FRF_MID              0x07
#define REG_FRF_LSB              0x08
#define REG_PA_CONFIG            0x09
#define REG_FIFO_ADDR_PTR        0x0D
#define REG_FIFO_TX_BASE_ADDR    0x0E
#define REG_FIFO_RX_BASE_ADDR    0x0F
#define REG_FIFO_RX_CURRENT_ADDR 0x10
#define REG_IRQ_FLAGS            0x12
#define REG_RX_NB_BYTES          0x13
#define REG_PAYLOAD_LENGTH       0x22
#define REG_VERSION              0x42

/* ================= I2C SENSOR ADDRESSES ================= */
#define BMP280_ADDR   (0x76 << 1)
#define HTS221_ADDR   (0x5F << 1)
#define LPS22HB_ADDR  (0x5D << 1)
#define LSM6DS3_ADDR  (0x6B << 1)
#define LIS3MDL_ADDR  (0x1E << 1)

/* ================= HTS221 REGISTERS ================= */
#define HTS221_WHO_AM_I     0x0F
#define HTS221_CTRL_REG1    0x20
#define HTS221_HUMID_OUT_L  0x28
#define HTS221_TEMP_OUT_L   0x2A
#define HTS221_H0_RH_X2     0x30
#define HTS221_H1_RH_X2     0x31
#define HTS221_T0_DEGC_X8   0x32
#define HTS221_T1_DEGC_X8   0x33
#define HTS221_T1T0_MSB     0x35
#define HTS221_H0_T0_OUT_L  0x36
#define HTS221_H1_T0_OUT_L  0x3A
#define HTS221_T0_OUT_L     0x3C
#define HTS221_T1_OUT_L     0x3E

/* ================= LPS22HB REGISTERS ================= */
#define LPS22HB_WHO_AM_I    0x0F
#define LPS22HB_CTRL_REG1   0x10
#define LPS22HB_PRES_OUT_XL 0x28

/* ================= LSM6DS3 REGISTERS ================= */
#define LSM6DS3_WHO_AM_I    0x0F
#define LSM6DS3_CTRL1_XL    0x10
#define LSM6DS3_CTRL2_G     0x11
#define LSM6DS3_OUTX_L_G    0x22
#define LSM6DS3_OUTX_L_XL   0x28

/* ================= LIS3MDL REGISTERS ================= */
#define LIS3MDL_WHO_AM_I    0x0F
#define LIS3MDL_CTRL_REG1   0x20
#define LIS3MDL_CTRL_REG2   0x21
#define LIS3MDL_CTRL_REG3   0x22
#define LIS3MDL_OUT_X_L     0x28

/* ================= BMP280 VARIABLES ================= */
uint8_t  bmp_addr = 0x76 << 1;
uint16_t dig_T1; int16_t dig_T2, dig_T3;
uint16_t dig_P1; int16_t dig_P2, dig_P3, dig_P4, dig_P5;
int16_t  dig_P6, dig_P7, dig_P8, dig_P9;
int32_t  t_fine;

/* ================= HTS221 CALIBRATION ================= */
static float   hts_H0_rh, hts_H1_rh, hts_T0_degC, hts_T1_degC;
static int16_t hts_H0_out, hts_H1_out, hts_T0_out, hts_T1_out;

/* ================= OLED CONFIG & FONT ================= */
uint8_t oled_addr = 0x3C << 1;
const uint8_t font5x7[][5] = {
  {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x4F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},
  {0x14,0x7F,0x14,0x7F,0x14},{0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},
  {0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},{0x00,0x1C,0x22,0x41,0x00},
  {0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},
  {0x20,0x10,0x08,0x04,0x02},{0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
  {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},
  {0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},
  {0x00,0x56,0x36,0x00,0x00},{0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},
  {0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},{0x32,0x49,0x79,0x41,0x3E},
  {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
  {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},
  {0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
  {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
  {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},
  {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
  {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43}
};

/* ================= RTOS GLOBALS ================= */
char shared_payload[200] = "Waiting for data...";

/* ================= FUNCTION PROTOTYPES ================= */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_ADC_Init(void);
static void MX_I2C1_Init(void);

void OLED_Command(uint8_t cmd);
void OLED_Data(uint8_t data);
void OLED_Init(void);
void OLED_Clear(void);
void OLED_SetCursor(uint8_t page, uint8_t col);
void OLED_WriteChar(char c);
void OLED_WriteString(uint8_t page, char* str);

void SensorDisplayTask(void *pvParameters);
void LoRaTask(void *pvParameters);

/* ================= OLED DRIVER ================= */
void OLED_Command(uint8_t cmd)
{
    uint8_t data[2] = {0x00, cmd};
    HAL_I2C_Master_Transmit(&hi2c1, oled_addr, data, 2, 100);
}

void OLED_Data(uint8_t data)
{
    uint8_t buf[2] = {0x40, data};
    HAL_I2C_Master_Transmit(&hi2c1, oled_addr, buf, 2, 100);
}

void OLED_Init(void)
{
    if(HAL_I2C_IsDeviceReady(&hi2c1,0x3C<<1,2,100)==HAL_OK) oled_addr=0x3C<<1;
    else if(HAL_I2C_IsDeviceReady(&hi2c1,0x3D<<1,2,100)==HAL_OK) oled_addr=0x3D<<1;
    uint8_t init_cmds[]={
        0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0x00,0x40,0x8D,0x14,0x20,0x02,
        0xA1,0xC8,0xDA,0x12,0x81,0xCF,0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0xAF
    };
    for(int i=0;i<(int)sizeof(init_cmds);i++) OLED_Command(init_cmds[i]);
}

void OLED_SetCursor(uint8_t page, uint8_t col)
{
    OLED_Command(0xB0|(page&0x07));
    OLED_Command(0x00|(col&0x0F));
    OLED_Command(0x10|((col>>4)&0x0F));
}

void OLED_Clear(void)
{
    for(int p=0;p<8;p++){
        OLED_SetCursor(p,0);
        for(int c=0;c<128;c++) OLED_Data(0x00);
    }
}

void OLED_WriteChar(char c)
{
    if(c>=' ' && c<='Z'){
        int idx=c-' ';
        for(int i=0;i<5;i++) OLED_Data(font5x7[idx][i]);
        OLED_Data(0x00);
    } else if(c>='a' && c<='z'){
        int idx=c-'a'+33;
        for(int i=0;i<5;i++) OLED_Data(font5x7[idx][i]);
        OLED_Data(0x00);
    } else {
        for(int i=0;i<6;i++) OLED_Data(0x00);
    }
}

void OLED_WriteString(uint8_t page, char* str)
{
    OLED_SetCursor(page,0);
    while(*str) OLED_WriteChar(*str++);
}

/* ================= BMP280 ================= */
void BMP280_Init(void)
{
    /* Try both possible BMP280 addresses */
    uint8_t id = 0;
    bmp_addr = 0x76 << 1;
    HAL_I2C_Mem_Read(&hi2c1, bmp_addr, 0xD0, 1, &id, 1, 100);
    if(id != 0x60 && id != 0x58) {
        bmp_addr = 0x77 << 1;
        HAL_I2C_Mem_Read(&hi2c1, bmp_addr, 0xD0, 1, &id, 1, 100);
    }

    uint8_t calib[24];
    HAL_I2C_Mem_Read(&hi2c1,bmp_addr,0x88,1,calib,24,100);
    dig_T1=(calib[1]<<8)|calib[0]; dig_T2=(calib[3]<<8)|calib[2];
    dig_T3=(calib[5]<<8)|calib[4]; dig_P1=(calib[7]<<8)|calib[6];
    dig_P2=(calib[9]<<8)|calib[8]; dig_P3=(calib[11]<<8)|calib[10];
    dig_P4=(calib[13]<<8)|calib[12]; dig_P5=(calib[15]<<8)|calib[14];
    dig_P6=(calib[17]<<8)|calib[16]; dig_P7=(calib[19]<<8)|calib[18];
    dig_P8=(calib[21]<<8)|calib[20]; dig_P9=(calib[23]<<8)|calib[22];
    uint8_t config=0xA0,ctrl=0x27;
    HAL_I2C_Mem_Write(&hi2c1,bmp_addr,0xF5,1,&config,1,100);
    HAL_I2C_Mem_Write(&hi2c1,bmp_addr,0xF4,1,&ctrl,1,100);
}

void BMP280_Read(int32_t* temp, uint32_t* press)
{
    uint8_t data[6];
    if(HAL_I2C_Mem_Read(&hi2c1,bmp_addr,0xF7,1,data,6,100)==HAL_OK){
        int32_t adc_P=(data[0]<<12)|(data[1]<<4)|(data[2]>>4);
        int32_t adc_T=(data[3]<<12)|(data[4]<<4)|(data[5]>>4);
        int32_t var1,var2;
        var1=((((adc_T>>3)-((int32_t)dig_T1<<1)))*((int32_t)dig_T2))>>11;
        var2=(((((adc_T>>4)-((int32_t)dig_T1))*((adc_T>>4)-((int32_t)dig_T1)))>>12)*((int32_t)dig_T3))>>14;
        t_fine=var1+var2;
        *temp=(t_fine*5+128)>>8;
        int64_t p1,p2,p;
        p1=((int64_t)t_fine)-128000;
        p2=p1*p1*(int64_t)dig_P6;
        p2=p2+((p1*(int64_t)dig_P5)<<17);
        p2=p2+(((int64_t)dig_P4)<<35);
        p1=((p1*p1*(int64_t)dig_P3)>>8)+((p1*(int64_t)dig_P2)<<12);
        p1=(((((int64_t)1)<<47)+p1))*((int64_t)dig_P1)>>33;
        if(p1==0){*press=0;return;}
        p=1048576-adc_P;
        p=(((p<<31)-p2)*3125)/p1;
        p1=(((int64_t)dig_P9)*(p>>13)*(p>>13))>>25;
        p2=(((int64_t)dig_P8)*p)>>19;
        p=((p+p1+p2)>>8)+(((int64_t)dig_P7)<<4);
        *press=(uint32_t)p;
    }
}

/* ================= HTS221 ================= */
static HAL_StatusTypeDef HTS_Read(uint8_t reg, uint8_t *buf, uint16_t len)
{
    if(len>1) reg|=0x80;
    HAL_StatusTypeDef st=HAL_I2C_Master_Transmit(&hi2c1,HTS221_ADDR,&reg,1,100);
    if(st!=HAL_OK) return st;
    return HAL_I2C_Master_Receive(&hi2c1,HTS221_ADDR,buf,len,100);
}

static HAL_StatusTypeDef HTS_Write(uint8_t reg, uint8_t val)
{
    uint8_t b[2]={reg,val};
    return HAL_I2C_Master_Transmit(&hi2c1,HTS221_ADDR,b,2,100);
}

uint8_t HTS221_Init(void)
{
    uint8_t id=0;
    HTS_Read(HTS221_WHO_AM_I,&id,1);
    if(id!=0xBC) return 0;
    HTS_Write(HTS221_CTRL_REG1,0x81);
    uint8_t buf[2],h0x2,h1x2,t0l,t1l,msb;
    HTS_Read(HTS221_H0_RH_X2,&h0x2,1);
    HTS_Read(HTS221_H1_RH_X2,&h1x2,1);
    hts_H0_rh=h0x2/2.0f; hts_H1_rh=h1x2/2.0f;
    HTS_Read(HTS221_T0_DEGC_X8,&t0l,1);
    HTS_Read(HTS221_T1_DEGC_X8,&t1l,1);
    HTS_Read(HTS221_T1T0_MSB,&msb,1);
    hts_T0_degC=(((msb&0x03)<<8)|t0l)/8.0f;
    hts_T1_degC=(((msb&0x0C)<<6)|t1l)/8.0f;
    HTS_Read(HTS221_H0_T0_OUT_L,buf,2);
    hts_H0_out=(int16_t)((buf[1]<<8)|buf[0]);
    HTS_Read(HTS221_H1_T0_OUT_L,buf,2);
    hts_H1_out=(int16_t)((buf[1]<<8)|buf[0]);
    HTS_Read(HTS221_T0_OUT_L,buf,2);
    hts_T0_out=(int16_t)((buf[1]<<8)|buf[0]);
    HTS_Read(HTS221_T1_OUT_L,buf,2);
    hts_T1_out=(int16_t)((buf[1]<<8)|buf[0]);
    return 1;
}

void HTS221_Read(int16_t *tempX100, uint16_t *humiX100)
{
    uint8_t buf[2];
    HTS_Read(HTS221_HUMID_OUT_L,buf,2);
    int16_t hr=(int16_t)((buf[1]<<8)|buf[0]);
    HTS_Read(HTS221_TEMP_OUT_L,buf,2);
    int16_t tr=(int16_t)((buf[1]<<8)|buf[0]);
    float h=hts_H0_rh+(hts_H1_rh-hts_H0_rh)*(float)(hr-hts_H0_out)/(float)(hts_H1_out-hts_H0_out);
    float t=hts_T0_degC+(hts_T1_degC-hts_T0_degC)*(float)(tr-hts_T0_out)/(float)(hts_T1_out-hts_T0_out);
    if(h>100.0f) h=100.0f;
    if(h<0.0f)   h=0.0f;
    *tempX100=(int16_t)(t*100.0f);
    *humiX100=(uint16_t)(h*100.0f);
}

/* ================= LPS22HB ================= */
uint8_t LPS22HB_Init(void)
{
    uint8_t id=0;
    HAL_I2C_Mem_Read(&hi2c1,LPS22HB_ADDR,LPS22HB_WHO_AM_I,1,&id,1,100);
    if(id!=0xB1) return 0;
    uint8_t ctrl=0x12;
    HAL_I2C_Mem_Write(&hi2c1,LPS22HB_ADDR,LPS22HB_CTRL_REG1,1,&ctrl,1,100);
    return 1;
}

uint16_t LPS22HB_ReadHpa(void)
{
    uint8_t buf[3];
    HAL_I2C_Mem_Read(&hi2c1,LPS22HB_ADDR,LPS22HB_PRES_OUT_XL|0x80,1,buf,3,100);
    int32_t raw=(int32_t)((buf[2]<<16)|(buf[1]<<8)|buf[0]);
    if(raw&0x800000) raw|=0xFF000000;
    return (uint16_t)(raw/4096);
}

/* ================= LSM6DS3 ================= */
uint8_t LSM6DS3_Init(void)
{
    /* Skip WHO_AM_I — just force configure */
    uint8_t ctrl = 0x44; /* CTRL3_C: BDU=1, IF_INC=1 */
    HAL_I2C_Mem_Write(&hi2c1, LSM6DS3_ADDR, 0x12, 1, &ctrl, 1, 100);
    ctrl = 0x60; /* CTRL1_XL: accel 416Hz ±2g */
    HAL_I2C_Mem_Write(&hi2c1, LSM6DS3_ADDR, 0x10, 1, &ctrl, 1, 100);
    ctrl = 0x60; /* CTRL2_G:  gyro  416Hz 250dps */
    HAL_I2C_Mem_Write(&hi2c1, LSM6DS3_ADDR, 0x11, 1, &ctrl, 1, 100);
    return 1;
}

void LSM6DS3_Read(int16_t *ax, int16_t *ay, int16_t *az,
                  int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[6] = {0};
    /* LSM6DS3 I2C: no 0x80 flag needed, IF_INC handles multi-byte */
    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_ADDR, 0x22, 1, buf, 6, 100);
    *gx = (int16_t)((buf[1]<<8)|buf[0]);
    *gy = (int16_t)((buf[3]<<8)|buf[2]);
    *gz = (int16_t)((buf[5]<<8)|buf[4]);
    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_ADDR, 0x28, 1, buf, 6, 100);
    *ax = (int16_t)((buf[1]<<8)|buf[0]);
    *ay = (int16_t)((buf[3]<<8)|buf[2]);
    *az = (int16_t)((buf[5]<<8)|buf[4]);
}

/* ================= LIS3MDL ================= */
uint8_t LIS3MDL_Init(void)
{
    /* Skip WHO_AM_I — just force configure */
    uint8_t ctrl = 0x78; /* CTRL_REG1: TEMP_EN=1, OM=ultra, ODR=40Hz */
    HAL_I2C_Mem_Write(&hi2c1, LIS3MDL_ADDR, 0x20, 1, &ctrl, 1, 100);
    ctrl = 0x00; /* CTRL_REG2: FS=±4 gauss */
    HAL_I2C_Mem_Write(&hi2c1, LIS3MDL_ADDR, 0x21, 1, &ctrl, 1, 100);
    ctrl = 0x00; /* CTRL_REG3: continuous-conversion mode */
    HAL_I2C_Mem_Write(&hi2c1, LIS3MDL_ADDR, 0x22, 1, &ctrl, 1, 100);
    ctrl = 0x0C; /* CTRL_REG4: OMZ=ultra high performance */
    HAL_I2C_Mem_Write(&hi2c1, LIS3MDL_ADDR, 0x23, 1, &ctrl, 1, 100);
    return 1;
}

void LIS3MDL_Read(int16_t *mx, int16_t *my, int16_t *mz)
{
    uint8_t buf[6] = {0};
    /* LIS3MDL I2C: set bit7 of sub-address for multi-byte auto-increment */
    HAL_I2C_Mem_Read(&hi2c1, LIS3MDL_ADDR, 0x28|0x80, 1, buf, 6, 100);
    *mx = (int16_t)((buf[1]<<8)|buf[0]);
    *my = (int16_t)((buf[3]<<8)|buf[2]);
    *mz = (int16_t)((buf[5]<<8)|buf[4]);
}

/* ================= ADC ================= */
uint16_t Read_ADC(uint32_t channel)
{
    ADC_ChannelConfTypeDef sConfig={0};
    sConfig.Channel=channel; sConfig.Rank=ADC_RANK_CHANNEL_NUMBER;
    HAL_ADC_ConfigChannel(&hadc,&sConfig);
    HAL_ADC_Start(&hadc);
    HAL_ADC_PollForConversion(&hadc,100);
    uint16_t val=HAL_ADC_GetValue(&hadc);
    HAL_ADC_Stop(&hadc);
    sConfig.Rank=ADC_RANK_NONE;
    HAL_ADC_ConfigChannel(&hadc,&sConfig);
    return val;
}

/* ================= LORA DRIVER ================= */
void LoRa_Write(uint8_t addr, uint8_t data)
{
    uint8_t tx[2]={addr|0x80,data};
    HAL_GPIO_WritePin(LORA_NSS_PORT,LORA_NSS_PIN,GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1,tx,2,100);
    HAL_GPIO_WritePin(LORA_NSS_PORT,LORA_NSS_PIN,GPIO_PIN_SET);
}

uint8_t LoRa_Read(uint8_t addr)
{
    uint8_t tx[2]={addr&0x7F,0x00},rx[2]={0};
    HAL_GPIO_WritePin(LORA_NSS_PORT,LORA_NSS_PIN,GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1,tx,rx,2,100);
    HAL_GPIO_WritePin(LORA_NSS_PORT,LORA_NSS_PIN,GPIO_PIN_SET);
    return rx[1];
}

void LoRa_Init(void)
{
    HAL_GPIO_WritePin(LORA_RST_PORT,LORA_RST_PIN,GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS(50));
    HAL_GPIO_WritePin(LORA_RST_PORT,LORA_RST_PIN,GPIO_PIN_SET);
    vTaskDelay(pdMS_TO_TICKS(50));
    LoRa_Write(REG_OP_MODE,0x00); vTaskDelay(pdMS_TO_TICKS(10));
    LoRa_Write(REG_OP_MODE,0x80); vTaskDelay(pdMS_TO_TICKS(10));
    LoRa_Write(REG_OP_MODE,0x81);
    LoRa_Write(REG_FRF_MSB,0x75);
    LoRa_Write(REG_FRF_MID,0x80);
    LoRa_Write(REG_FRF_LSB,0x00);
    LoRa_Write(REG_PA_CONFIG,0x00);
}

void LoRa_Transmit(uint8_t *payload, uint8_t size)
{
    LoRa_Write(REG_OP_MODE,0x81);
    LoRa_Write(REG_PA_CONFIG,0x00);
    HAL_GPIO_WritePin(LORA_ANT_PORT,LORA_ANT_PIN,GPIO_PIN_SET);
    LoRa_Write(REG_FIFO_ADDR_PTR,0x80);
    LoRa_Write(REG_FIFO_TX_BASE_ADDR,0x80);
    for(int i=0;i<size;i++) LoRa_Write(REG_FIFO,payload[i]);
    LoRa_Write(REG_PAYLOAD_LENGTH,size);
    LoRa_Write(REG_OP_MODE,0x83);
    uint32_t start=xTaskGetTickCount();
    while((LoRa_Read(REG_IRQ_FLAGS)&0x08)==0){
        if((xTaskGetTickCount()-start)>pdMS_TO_TICKS(1000)) break;
        vTaskDelay(1);
    }
    LoRa_Write(REG_IRQ_FLAGS,0x08);
}

void LoRa_Set_RX(void)
{
    LoRa_Write(REG_OP_MODE,0x81);
    LoRa_Write(REG_PA_CONFIG,0x00);
    HAL_GPIO_WritePin(LORA_ANT_PORT,LORA_ANT_PIN,GPIO_PIN_RESET);
    LoRa_Write(REG_FIFO_ADDR_PTR,LoRa_Read(REG_FIFO_RX_BASE_ADDR));
    LoRa_Write(REG_PAYLOAD_LENGTH,255);
    LoRa_Write(REG_OP_MODE,0x85);
}

/* ================= RTOS TASKS ================= */

void SensorDisplayTask(void *pvParameters)
{
    vTaskDelay(pdMS_TO_TICKS(200));

    OLED_Init();
    OLED_Clear();
    OLED_WriteString(0,"Initializing...");

    BMP280_Init();

    uint8_t hts_ok  = HTS221_Init();
    uint8_t lps_ok  = LPS22HB_Init();
    uint8_t lsm_ok  = LSM6DS3_Init();
    uint8_t lis_ok  = LIS3MDL_Init();

    /* Print sensor init status to PuTTY */
    char msg[80];
    uint8_t id = 0;

    sprintf(msg,"\r\n=== I2C BUS SCAN ===\r\n");
    HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);
    for(uint8_t a=0x08;a<0x78;a++){
        if(HAL_I2C_IsDeviceReady(&hi2c1,a<<1,1,10)==HAL_OK){
            sprintf(msg,"Found device at 0x%02X\r\n",a);
            HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);
        }
    }
    sprintf(msg,"=== END SCAN ===\r\n\r\n");
    HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

    /* BMP280 WHO_AM_I at reg 0xD0 */
    HAL_I2C_Mem_Read(&hi2c1, bmp_addr, 0xD0, 1, &id, 1, 100);
    sprintf(msg,"BMP280 : %s (ID=0x%02X addr=0x%02X)\r\n",
            (id==0x60||id==0x58)?"OK":"FAIL", id, bmp_addr>>1);
    HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

    HAL_I2C_Mem_Read(&hi2c1, HTS221_ADDR, HTS221_WHO_AM_I, 1, &id, 1, 100);
    sprintf(msg,"HTS221 : %s (ID=0x%02X)\r\n", hts_ok?"OK":"FAIL", id);
    HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

    HAL_I2C_Mem_Read(&hi2c1, LPS22HB_ADDR, LPS22HB_WHO_AM_I, 1, &id, 1, 100);
    sprintf(msg,"LPS22HB: %s (ID=0x%02X)\r\n", lps_ok?"OK":"FAIL", id);
    HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_ADDR, LSM6DS3_WHO_AM_I, 1, &id, 1, 100);
    sprintf(msg,"LSM6DS3: %s (ID=0x%02X)\r\n", lsm_ok?"OK":"FAIL", id);
    HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

    HAL_I2C_Mem_Read(&hi2c1, LIS3MDL_ADDR, LIS3MDL_WHO_AM_I, 1, &id, 1, 100);
    sprintf(msg,"LIS3MDL: %s (ID=0x%02X)\r\n", lis_ok?"OK":"FAIL", id);
    HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

    char local_payload[200];
    char line[32];

    for(;;)
    {
        /* ── Read existing sensors ── */
        uint16_t mq135 = Read_ADC(ADC_CHANNEL_1);
        uint16_t mq4   = Read_ADC(ADC_CHANNEL_4);
        uint16_t mq7   = Read_ADC(ADC_CHANNEL_8);
        uint8_t  vib   = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9);

        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8,
                          vib==GPIO_PIN_SET ? GPIO_PIN_SET : GPIO_PIN_RESET);

        /* ── Read LRWAN_NS1 sensors ── */
        int16_t  hts_tempX100=0; uint16_t hts_humiX100=0;
        uint16_t lps_hpa=0;
        int16_t  ax=0,ay=0,az=0,gx=0,gy=0,gz=0;
        int16_t  mx=0,my=0,mz=0;

        if(hts_ok)  HTS221_Read(&hts_tempX100, &hts_humiX100);
        if(lps_ok)  lps_hpa = LPS22HB_ReadHpa();
        LSM6DS3_Read(&ax,&ay,&az,&gx,&gy,&gz);
        LIS3MDL_Read(&mx,&my,&mz);

        /* Integer split for display */
        int16_t  tW=hts_tempX100/100;
        uint16_t tF=(uint16_t)(hts_tempX100<0?-hts_tempX100:hts_tempX100)%100;
        uint16_t hW=hts_humiX100/100;
        uint16_t hF=hts_humiX100%100;

        /* ── PuTTY output ── */
        sprintf(msg,"\r\n--- Sensor Readings ---\r\n");
        HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

        sprintf(msg,"MQ135:%u MQ4:%u MQ7:%u VIB:%s\r\n",
                mq135,mq4,mq7,vib?"IDLE":"DETECT");
        HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

        sprintf(msg,"HTS221 Temp:%d.%02uC Humi:%u.%02u%%\r\n",
                tW,tF,hW,hF);
        HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

        sprintf(msg,"LPS22HB Pres:%uhPa\r\n", lps_hpa);
        HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

        /* Convert to mg (1g = 8192 LSB for ±2g range) and mdps */
        int16_t ax_mg = (int32_t)ax * 1000 / 8192;
        int16_t ay_mg = (int32_t)ay * 1000 / 8192;
        int16_t az_mg = (int32_t)az * 1000 / 8192;
        sprintf(msg,"LSM6DS3 Accel:%dmg,%dmg,%dmg Gyro:%d,%d,%d\r\n",
                ax_mg,ay_mg,az_mg,gx,gy,gz);
        HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

        sprintf(msg,"LIS3MDL Mag:%d,%d,%d\r\n", mx,my,mz);
        HAL_UART_Transmit(&huart2,(uint8_t*)msg,strlen(msg),100);

        /* ── OLED ── */
        OLED_Clear();
        sprintf(line,"MQ:%u %u %u",mq135,mq4,mq7);
        OLED_WriteString(0,line);
        sprintf(line,"VIB:%s",vib?"IDLE":"DETECT");
        OLED_WriteString(1,line);
        sprintf(line,"T:%d.%02uC H:%u%%",tW,tF,hW);
        OLED_WriteString(2,line);
        sprintf(line,"P:%uhPa",lps_hpa);
        OLED_WriteString(3,line);
        sprintf(line,"Ax:%d Ay:%d",ax_mg,ay_mg);
        OLED_WriteString(4,line);
        sprintf(line,"Az:%d",az_mg);
        OLED_WriteString(5,line);
        sprintf(line,"Mx:%d My:%d",mx,my);
        OLED_WriteString(6,line);
        sprintf(line,"Mz:%d",mz);
        OLED_WriteString(7,line);

        /* ── Shared payload for LoRa TX ── */
        snprintf(local_payload,sizeof(local_payload),
                 "MQ:%u,%u,%u VIB:%d "
                 "HTS:%d.%02uC,%u.%02u%% "
                 "LPS:%uhPa "
                 "ACC:%d,%d,%dmg "
                 "MAG:%d,%d,%d",
                 mq135,mq4,mq7,(int)vib,
                 tW,tF,hW,hF,
                 lps_hpa,
                 ax_mg,ay_mg,az_mg,
                 mx,my,mz);

        taskENTER_CRITICAL();
        strcpy(shared_payload,local_payload);
        taskEXIT_CRITICAL();

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void LoRaTask(void *pvParameters)
{
    vTaskDelay(pdMS_TO_TICKS(500));
    LoRa_Init();

    char msg[100];
    uint8_t version=LoRa_Read(REG_VERSION);
    int len=sprintf(msg,"\r\n--- RTOS BOOT --- LoRa Ver:0x%02X\r\n",version);
    HAL_UART_Transmit(&huart2,(uint8_t*)msg,len,100);

    char tx_buffer[200];
    char rx_buffer[256];

    /* Initial 6s RX */
    HAL_UART_Transmit(&huart2,(uint8_t*)"\r\n[STARTUP] Listening 6s...\r\n",29,100);
    LoRa_Set_RX();
    for(int i=0;i<120;i++){
        if(LoRa_Read(REG_IRQ_FLAGS)&0x40){
            uint8_t rx_len=LoRa_Read(REG_RX_NB_BYTES);
            LoRa_Write(REG_FIFO_ADDR_PTR,LoRa_Read(REG_FIFO_RX_CURRENT_ADDR));
            if(rx_len>254) rx_len=254;
            for(int j=0;j<rx_len;j++) rx_buffer[j]=LoRa_Read(REG_FIFO);
            rx_buffer[rx_len]='\0';
            LoRa_Write(REG_IRQ_FLAGS,0x50);
            int n=snprintf(msg,sizeof(msg),"--> RECV: %s\r\n",rx_buffer);
            HAL_UART_Transmit(&huart2,(uint8_t*)msg,n,100);
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    /* Main TX/RX loop */
    for(;;){
        taskENTER_CRITICAL();
        strcpy(tx_buffer,shared_payload);
        taskEXIT_CRITICAL();

        int tx_len=strlen(tx_buffer);
        HAL_UART_Transmit(&huart2,(uint8_t*)"\r\n[TX] ",7,100);
        HAL_UART_Transmit(&huart2,(uint8_t*)tx_buffer,tx_len,100);
        HAL_UART_Transmit(&huart2,(uint8_t*)"\r\n",2,100);

        LoRa_Transmit((uint8_t*)tx_buffer,tx_len);
        vTaskDelay(pdMS_TO_TICKS(2000));

        HAL_UART_Transmit(&huart2,(uint8_t*)"[RX] Listening...\r\n",19,100);
        LoRa_Set_RX();
        uint8_t rx_count = 0;
        for(int i=0;i<40;i++){
            if(LoRa_Read(REG_IRQ_FLAGS)&0x40){
                uint8_t rx_len=LoRa_Read(REG_RX_NB_BYTES);
                LoRa_Write(REG_FIFO_ADDR_PTR,LoRa_Read(REG_FIFO_RX_CURRENT_ADDR));
                if(rx_len>64) rx_len=64;
                for(int j=0;j<rx_len;j++) rx_buffer[j]=LoRa_Read(REG_FIFO);
                LoRa_Write(REG_IRQ_FLAGS,0x50);
                rx_count++;

                /* Check if packet is printable text */
                uint8_t is_text = 1;
                for(int j=0;j<rx_len;j++){
                    if(rx_buffer[j]<0x20 && rx_buffer[j]!='\r' && rx_buffer[j]!='\n')
                    { is_text=0; break; }
                }

                if(is_text){
                    rx_buffer[rx_len]='\0';
                    int n=snprintf(msg,sizeof(msg),
                        "[RX#%u] %s\r\n", rx_count, rx_buffer);
                    HAL_UART_Transmit(&huart2,(uint8_t*)msg,n,100);
                } else {
                    /* Binary — print as hex */
                    int n=snprintf(msg,sizeof(msg),"[RX#%u] HEX(%u): ",rx_count,rx_len);
                    HAL_UART_Transmit(&huart2,(uint8_t*)msg,n,100);
                    for(int j=0;j<rx_len;j++){
                        snprintf(msg,sizeof(msg),"%02X ",rx_buffer[j]);
                        HAL_UART_Transmit(&huart2,(uint8_t*)msg,3,100);
                    }
                    HAL_UART_Transmit(&huart2,(uint8_t*)"\r\n",2,100);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if(rx_count==0)
            HAL_UART_Transmit(&huart2,(uint8_t*)"[RX] Nothing received\r\n",23,100);
    }
}

/* ================= MAIN ================= */
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_SPI1_Init();
    MX_ADC_Init();
    MX_I2C1_Init();

    xTaskCreate(SensorDisplayTask,"SensorTask",1024,NULL,1,NULL);
    xTaskCreate(LoRaTask,"LoRaTask",768,NULL,1,NULL);

    vTaskStartScheduler();
    while(1){}
}

/* ================= PERIPHERAL INIT ================= */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef o={0}; RCC_ClkInitTypeDef c={0};
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    o.OscillatorType=RCC_OSCILLATORTYPE_MSI;
    o.MSIState=RCC_MSI_ON;
    o.MSIClockRange=RCC_MSIRANGE_5;
    HAL_RCC_OscConfig(&o);
    c.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|
                RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    c.SYSCLKSource=RCC_SYSCLKSOURCE_MSI;
    HAL_RCC_ClockConfig(&c,FLASH_LATENCY_0);
}

static void MX_ADC_Init(void)
{
    __HAL_RCC_ADC1_CLK_ENABLE();
    hadc.Instance=ADC1;
    hadc.Init.ClockPrescaler=ADC_CLOCK_SYNC_PCLK_DIV1;
    hadc.Init.Resolution=ADC_RESOLUTION_12B;
    hadc.Init.ScanConvMode=ADC_SCAN_DIRECTION_FORWARD;
    hadc.Init.ContinuousConvMode=DISABLE;
    hadc.Init.DiscontinuousConvMode=DISABLE;
    hadc.Init.DataAlign=ADC_DATAALIGN_RIGHT;
    hadc.Init.SamplingTime=ADC_SAMPLETIME_160CYCLES_5;
    HAL_ADC_Init(&hadc);
}

static void MX_SPI1_Init(void)
{
    __HAL_RCC_SPI1_CLK_ENABLE();
    hspi1.Instance=SPI1;
    hspi1.Init.Mode=SPI_MODE_MASTER;
    hspi1.Init.Direction=SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize=SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity=SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase=SPI_PHASE_1EDGE;
    hspi1.Init.NSS=SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_16;
    hspi1.Init.FirstBit=SPI_FIRSTBIT_MSB;
    HAL_SPI_Init(&hspi1);
}

static void MX_I2C1_Init(void)
{
    __HAL_RCC_I2C1_CLK_ENABLE();
    hi2c1.Instance=I2C1;
    hi2c1.Init.Timing=0x00300F38;  /* ~100kHz at MSI 2MHz — slower = more reliable */
    hi2c1.Init.OwnAddress1=0;
    hi2c1.Init.AddressingMode=I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode=I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2=0;
    hi2c1.Init.GeneralCallMode=I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode=I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c1);
}

static void MX_USART2_UART_Init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    huart2.Instance=USART2;
    huart2.Init.BaudRate=115200;
    huart2.Init.WordLength=UART_WORDLENGTH_8B;
    huart2.Init.StopBits=UART_STOPBITS_1;
    huart2.Init.Parity=UART_PARITY_NONE;
    huart2.Init.Mode=UART_MODE_TX_RX;
    HAL_UART_Init(&huart2);
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef g={0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* ADC analog pins — MQ135=PA1, MQ4=PA4, MQ7=PB0 (NTC PA0 REMOVED) */
    g.Pin=GPIO_PIN_1|GPIO_PIN_4;
    g.Mode=GPIO_MODE_ANALOG; g.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA,&g);
    g.Pin=GPIO_PIN_0; HAL_GPIO_Init(GPIOB,&g);

    /* SPI1 PA5=SCK PA6=MISO PA7=MOSI */
    g.Pin=GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7;
    g.Mode=GPIO_MODE_AF_PP; g.Speed=GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate=GPIO_AF0_SPI1;
    HAL_GPIO_Init(GPIOA,&g);

    /* I2C1 PB8=SCL PB9=SDA */
    g.Pin=GPIO_PIN_8|GPIO_PIN_9;
    g.Mode=GPIO_MODE_AF_OD; g.Pull=GPIO_PULLUP;
    g.Alternate=GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB,&g);

    /* USART2 PA2=TX PA3=RX */
    g.Pin=GPIO_PIN_2|GPIO_PIN_3;
    g.Mode=GPIO_MODE_AF_PP; g.Pull=GPIO_NOPULL;
    g.Alternate=GPIO_AF4_USART2;
    HAL_GPIO_Init(GPIOA,&g);

    /* LoRa NSS PB6 */
    g.Pin=LORA_NSS_PIN; g.Mode=GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(LORA_NSS_PORT,&g);
    HAL_GPIO_WritePin(LORA_NSS_PORT,LORA_NSS_PIN,GPIO_PIN_SET);

    /* LoRa RST PC7 */
    g.Pin=LORA_RST_PIN; HAL_GPIO_Init(LORA_RST_PORT,&g);

    /* Antenna switch PC1 */
    g.Pin=LORA_ANT_PIN; HAL_GPIO_Init(LORA_ANT_PORT,&g);

    /* LED PA8 output */
    g.Pin=GPIO_PIN_8; g.Mode=GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOA,&g);

    /* Vibration PA9 input */
    g.Pin=GPIO_PIN_9; g.Mode=GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOA,&g);
}

void Error_Handler(void) { __disable_irq(); while(1){} }
