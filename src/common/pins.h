#pragma once

#define GPS_SERIAL Serial7
#define GPS_BAUD 38400

#define GSM_SERIAL Serial8
#define GSM_BAUD 115200

#define IMU_SERIAL Serial2
#define IMU_BAUD 921600

#define PH_SERIAL Serial1
#define PH_BAUD 9600

#define HWT_EN_PIN 20      // CONTROLLED_HWT
#define PH_EN_PIN 21       // CONTROLLED_PH
#define TEMP_EN_PIN 22     // CONTROLLED_TEMP
#define GPS_EN_PIN 41      // CONTROLLED_GPS


#define INA_SDA 17
#define INA_SCL 16
#define INA226_ADDR 0x40


#define LCD_SDA 25
#define LCD_SCL 24
#define LCD_ADDR 0x27
#define GPS_BAUD 38400

#define TEMP_PIN 23       