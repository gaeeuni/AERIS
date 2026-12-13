/*
 * fan_app.h  -  AERIS N4 (CMU, 냉각계통 감시) 팬 제어/회전수 감시
 *
 * main.c 에서 osKernelInitialize() 다음, osKernelStart() 앞에
 *     FanApp_Start();
 * 한 줄만 호출하면 된다.
 */
#ifndef FAN_APP_H
#define FAN_APP_H

#include "main.h"

void FanApp_Start(void);

#endif /* FAN_APP_H */
