//
// Created by 马皓然 on 2025/11/27.
//
#include "remote_driver.h"
#include "chassis_driver.h"
#include "Task_chassis.h"
#include "Task_dji_control.h"

#include "ClimbStairs.h"
#include "debug.h"
#include "dji_3508_2006_motor.h"
#include "global_motor_conf.h"
#include "Hfsm.h"
#include "lift_walk_controller.h"
#include "motor_registry.h"
#include "queue.h"

void StartTask_dji(void *argument)
{
    /* USER CODE BEGIN StartTask_dji */
    TickType_t xLastWakeTime;
    Motor_Rx_Queue_t rx_msg_tmp;
    const TickType_t xFrequency = pdMS_TO_TICKS(1);
    osDelay(2000);
    Motor_Registry_Init();

    osDelay(500);
    Motor_SetZero(XIAOMI_MOTOR1_G);
    osDelay(20);
    Motor_SetZero(XIAOMI_MOTOR2_G);
    osDelay(20);
    // Set_OneArmAngle(LIFT_WALK_LEFT, 0.3f, 1);
    // Set_OneArmAngle(LIFT_WALK_RIGHT, 0.3f, 1);
    send_flag_to_up(XIAOMI_SLIDER_VACUMM_OPEN,1);
    // Motor_StartSmoothGotoMIT(UNITREE_GO_M8010_6_MOTOR1_G,
    //                          0.5f,
    //                          1.0f,
    //                          0.08f,
    //                          0.01f,
    //                          0.0f);
    // Motor_StartSmoothGotoMIT(UNITREE_GO_M8010_6_MOTOR2_G,
    //                          -0.5f,
    //                          1.0f,
    //                          0.08f,
    //                          0.01f,
    //                          0.0f);
    // g_motor_list[DM_FRONT_RIGHT_G].set_speed(&g_motor_list[DM_FRONT_RIGHT_G],20.0f);
    // g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G],20);
    // if (g_motor_list[DM_FRONT_LEFT_G].set_speed != NULL) {
    //     g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G],200);
    // }

    // g_motor_list[DM_FRONT_LEFT_G].set_mit(
    //     &g_motor_list[DM_FRONT_LEFT_G],
    //     0.0f,
    //     0.0f,
    //     0.5f,
    //     0.2f,
    //     0.0f
    // );
    // //osDelay(1000);
    // Motor_StartSmoothGotoMIT(XIAOMI_MOTOR1_G, 0.1f, 10.0f, 50.0f, 1.0f, 0.0f);
    // Motor_StartSmoothGotoMIT(XIAOMI_MOTOR2_G, 0.1f, 10.0f, 50.0f, 1.0f, 0.0f);
//     Motor_StartSmoothGotoMIT(
//     UNITREE_GO_M8010_6_MOTOR2_G,
//     4.71f,   // 目标位置，单位 rad
//     5.0f,    // 最大速度，单位 rad/s，不能是 0
//     0.05f,   // kp
//     0.01f,   // kd
//     0.0f     // 前馈力矩
//     );
    // float now = g_unitree_go_m8010_6_motor_registry[UNITREE_GO_M8010_6_Motor1].feedback.angle;
    //
    // g_motor_list[UNITREE_GO_M8010_6_MOTOR1_G].set_mit(
    //     &g_motor_list[UNITREE_GO_M8010_6_MOTOR1_G],
    //     3.1415926f,
    //     0.0f,
    //     0.1f,
    //     0.01f,
    //     0.0f
    // );


   //g_motor_list[UNITREE_GO_M8010_6_MOTOR1_G].set_position(&g_motor_list[UNITREE_GO_M8010_6_MOTOR1_G],3.1415926f,1.0f);
//     Motor_StartSmoothGotoMIT(
//     UNITREE_GO_M8010_6_MOTOR1_G,
//     0.1f,
//     5.0f,
//     0.03f,
//     0.01f,
//     0.0f
// );


    //g_motor_list[XIAOMI_MOTOR1_G].set_zero(&g_motor_list[XIAOMI_MOTOR1_G]);
    //Motor_StartSmoothGotoMIT(XIAOMI_MOTOR1_G, 1.0f, 10.0f, 50.0f, 1.0f, 0.0f);
     // Motor_StartSmoothGotoMIT(DM_FRONT_LEFT_G, 1.0f, 1.0f, 0.5f, 0.2f, 0.0f);
    // g_motor_list[XIAOMI_MOTOR1_G].set_zero(&g_motor_list[XIAOMI_MOTOR1_G]);
    //  g_motor_list[XIAOMI_MOTOR1_G].set_mit(&g_motor_list[XIAOMI_MOTOR1_G],6.28f,0.0f,0.1f,0.01f,0.0f);
    //dm_motor_set_control_mode(&g_dm_motor_registry[DM_Motor1], spd_mode, 1);
    // g_motor_list[XIAOMI_MOTOR1_G].set_speed(&g_motor_list[XIAOMI_MOTOR1_G],2.0f);
    // g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G],2.0f);
    // g_motor_list[DM_FRONT_LEFT_G].enable(&g_motor_list[DM_FRONT_LEFT_G]);
    // osDelay(2000);

    // g_motor_list[BLAZER_FOC_MOTOR1_G].set_speed(&g_motor_list[BLAZER_FOC_MOTOR1_G],60.f);
    xLastWakeTime = xTaskGetTickCount();
    /* Infinite loop */
    for(;;)
    {
        //Motor_Registry_Init();
        // g_dm_motor_registry[DM_Motor1].ctrl.mode = mit_mode;
        // dm_motor_enable(&g_dm_motor_registry[DM_Motor1]);
         //g_motor_list[DM_FRONT_LEFT_G].set_mit(&g_motor_list[DM_FRONT_LEFT_G], 10.0f,0.0f,2.0f,0.1f,0.0f);
        //g_motor_list[DM_FRONT_LEFT_G].set_position(&g_motor_list[DM_FRONT_LEFT_G], 10.0f, 2.0f);
        //Motor_SetMIT(DM_FRONT_LEFT_G, 5.0f, 0.0f, 2.0f, 0.1f, 0.0f);
        while (xQueueReceive((QueueHandle_t)motorRxQueueHandle, &rx_msg_tmp, 0) == pdPASS) // 0表示不等待
        {
            Motor_Feedback_Dispatch(rx_msg_tmp.hfdcan, rx_msg_tmp.id, rx_msg_tmp.data);
        }

        Motor_All_Control_Loop();

        xLastWakeTime = xTaskGetTickCount();
        vTaskDelayUntil( &xLastWakeTime, xFrequency);
    }
    /* USER CODE END StartTask_dji */
}
