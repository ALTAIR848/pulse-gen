/**
 * @file    can_app.h
 * @brief   CAN应用层: ACDC电源实例管理(仿jxps-deep-osc的acdc_can分层)
 */
#ifndef __CAN_APP_H
#define __CAN_APP_H

#include <stdint.h>
#include "can_driver.h"
#include "acdc_common.h"

extern ACDC acdc1;      /* gw电源实例(地址0x80), 后续UI/控制逻辑直接操作此实例 */

void can_app_init(void);        /* 启动CAN+过滤, 初始化acdc1 */
void can_app_1s_task(void);     /* 主循环1秒调度: 发送acdc1心跳 */

#endif /* __CAN_APP_H */
