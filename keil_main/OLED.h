#ifndef OLED_H
#define OLED_H

#include <stdint.h>

#define OLED_ROWS 8U
#define OLED_COLS 21U

void    OLED_Init(void);                       /* blocking, once at boot */
uint8_t OLED_Ok(void);                         /* module ACKed at OLED_ADDR */
void    OLED_Print(uint32_t row, const char *s, uint8_t inverted);  /* into the draft frame */
void    OLED_Show(void);                       /* hand the draft frame to the pump */
void    OLED_Task(void);                       /* main loop: moves bytes, never waits */
uint32_t OLED_Frames(void);                    /* frames fully sent */

#endif
