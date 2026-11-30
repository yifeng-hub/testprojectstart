#ifndef PANEL_TASK_H
#define PANEL_TASK_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    Soft_Mode = 0U, /* 轻柔模式 */
    Strong    = 1U  /* 强劲模式 */
} panel_mode_t;

/* 全局状态变量，方便在 Keil Watch 窗口直接监控 */
extern panel_mode_t g_panel_mode;
extern uint8_t g_panel_gear;

bool Panel_TaskCreate(void);

#endif
