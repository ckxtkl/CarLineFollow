/**
  ******************************************************************************
  * @file    oled.h
  * @brief   0.96" SSD1306 OLED（I2C，128×64）驱动 —— 只做「文本调试屏」
  ******************************************************************************
  * 接线：VCC-3.3V  GND-GND  SCL-PB10(I2C2_SCL)  SDA-PB11(I2C2_SDA)
  *       地址 0x3C（8 位写地址 0x78）
  ******************************************************************************
  */
#ifndef __OLED_H
#define __OLED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define OLED_I2C_ADDR    0x78U              /* 7-bit 0x3C << 1 */
#define OLED_WIDTH       128U
#define OLED_HEIGHT      64U
#define OLED_PAGES       (OLED_HEIGHT / 8U) /* 8 页，每页 8 行像素 */

void OLED_Init(I2C_HandleTypeDef *hi2c);    /* 传 &hi2c2；失败则后续调用全部空转 */
uint8_t OLED_IsReady(void);                 /* 1 = 屏在线并且初始化成功 */

void OLED_Clear(void);                      /* 清帧缓冲（不发 I2C） */
void OLED_Refresh(void);                    /* 整屏发送：8 页连续发（阻塞，约 8×3ms @400k）*/
void OLED_FlushPage(uint8_t page);          /* 只发一页（128 字节，约 3ms @400k）*/
void OLED_FlushChunk(uint8_t page, uint8_t chunk); /* 发一页里的一块（32 字节，约 0.8ms）*/
void OLED_ShowString(uint8_t x, uint8_t page, const char *str); /* 6×8 等宽字，x 像素，page 0~7 */
void OLED_ShowString16(uint8_t x, uint8_t page, const char *str); /* 大字（6x16），page 只能 0/2/4/6 */

#ifdef __cplusplus
}
#endif

#endif /* __OLED_H */
