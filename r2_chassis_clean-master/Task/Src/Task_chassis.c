//
// Created by 马皓然 on 2025/11/27.
//
#include "remote_driver.h"
#include "chassis_driver.h"
#include "Task_chassis.h"
#include "chassis_path.h"
#include "dji_3508_2006_motor.h"
#include "ClimbStairs.h"
#include "SEGGER_RTT.h"
#include "stdio.h"
#include "stm32g4xx_hal.h"  // 根据你的MCU型号选择对应的头文件
#include "usart.h"
#include "path.h"
#include "Task_chassis.h"
#include "chassis_pid.h"
#include "locator_driver.h"
#include "Hfsm.h"
#include "motor_registry.h"
#include "global_motor_conf.h"

int turning_flag=1;//判断车子左右运动状态
int chassis_control_cnt;
int button3_flag=0;
int button4_flag=0;
int button2_flag=0;
int button5_flag=0;
bool valve_state=0;
int climb_test_cnt=0;

void StartTask_chassis(void *argument)
{
    /* USER CODE BEGIN StartTask_chassis */
    remote_engineer_t rc_engineer_data;
    chassis_control_cnt=0;

    //go_path_test
    PID_Init();
    path_init_test();

    /* Infinite loop */
    for(;;)
    {
        if (chassis_control_cnt>=20)//失联超过200ms,速度衰减
        {
            rc_engineer_data.vx*=0.95;
            rc_engineer_data.vy*=0.95;
            rc_engineer_data.vw*=0.95;
            cha_remote(rc_engineer_data.vx,
                       rc_engineer_data.vy,
                       rc_engineer_data.vw);
            //cha_remote(0,0,0);
        }else
        {
            chassis_control_cnt++;
            // SEGGER_RTT_SetTerminal(0);
            // 使用 Remote_GetEngineerData 确保在互斥量保护下安全读取
            if (Remote_GetEngineerData(&rc_engineer_data) == pdPASS)
            {
                //手动模式 左边两拨杆全往上
                if (rc_engineer_data.mode == CHASSIS_MODE_MANUAL)
                {
                    vec2 v_world,remote;
                    remote.x=rc_engineer_data.vx;
                    remote.y=rc_engineer_data.vy;
                    v_world= change_world_to_local(remote,lcResult.r);
                    // 将遥控器工程量速度 (vx, vy, vw) 传入底盘驱动
                    cha_remote(v_world.x,
                               v_world.y,
                               rc_engineer_data.vw);
                    //最右边拨杆往上
                    if (rc_engineer_data.test_mode==CLIMB_MODE) {
                        if (climb_test_cnt==0)
                        {
                            // Point_struct now_point = {lcResult.x,lcResult.y};
                            // init_single_line_path(&path_test,now_point,entry_point[1],lcResult.r,0);
                            // if (go_path_control(&path_test, spd_test) == 1){
                            //     climb_test_cnt++;
                            // }
                            climb_test_cnt=1;
                        }
                        else if (climb_test_cnt==1)
                        {
                            if (ClimbStairs(12,1)) {
                                climb_test_cnt++;
                            };
                        }
                        else if (climb_test_cnt==2)
                        {
                            if (DownStairs(0,3)) {
                                //climb_test_cnt++;
                            };
                        }
                        else if (climb_test_cnt==3)
                        {
                            if (ClimbStairs(1,4)) {
                                climb_test_cnt=-1;
                            };
                        }
                    }//最右边拨杆在中间
                    else if (rc_engineer_data.test_mode==DOWN_MODE) {
                        if (climb_test_cnt==0)
                        {
                            if (DownStairs(0,3)) {
                                climb_test_cnt=-1;
                            };
                        }
                        //DownStairs();
                    }//最右边拨杆往下
                    else if (rc_engineer_data.test_mode==UP_MODE) {

                    }
                }
                //自动模式 左边两拨杆全放中间
                else if (rc_engineer_data.mode == CHASSIS_MODE_AUTO)
                {
                     // if (ClimbLift_RunStep())
                     // {
                     //     //ClimbLift_Stop();
                     // };
                    chassis_auto_control(&g_robot_ctx);
                }
                //测试模式 左边两拨杆不知道
                else if (rc_engineer_data.mode == CHASSIS_MODE_TEST)
                {

                }
                else // 其他模式 (待机/自动)，底盘速度清零
                {
                    // 停止底盘，发送 (0, 0, 0) 指令
                    cha_remote(0.0f, 0.0f, 0.0f);
                    if (climb_test_cnt==0){

                    }
                    climb_cnt=0;
                    down_cnt=0;
                }

                if (rc_engineer_data.button1 == 1)
                {
                    climb_cnt=0;
                    climb_test_cnt=0;
                    // send_flag_to_up(CHASSIS_VACUMM_OPEN,1);
                    // send_flag_to_up(XIAOMI_SLIDER_VACUMM_OPEN,1);
                    // send_flag_to_up(UPPER_CAN_ID_MC_ASSEMBLE,1);
                //     if (g_motor_list[DM_FRONT_LEFT_G].set_speed!=NULL && g_motor_list[DM_FRONT_RIGHT_G].set_speed!=NULL)
                //     {
                //         g_motor_list[DM_FRONT_RIGHT_G].set_speed(&g_motor_list[DM_FRONT_RIGHT_G],20.0f);
                //         g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G],20.0f);
                //     }
                //
                // }else {
                //     //MF_flag = 0;
                //     if (g_motor_list[DM_FRONT_LEFT_G].set_speed!=NULL && g_motor_list[DM_FRONT_RIGHT_G].set_speed!=NULL)
                //     {
                //         g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G],0.0f);
                //         g_motor_list[DM_FRONT_RIGHT_G].set_speed(&g_motor_list[DM_FRONT_RIGHT_G],0.0f);
                //     }
                }
                //按键2
                if (rc_engineer_data.button2 == 1)
                {
                    if (button2_flag==0)
                    {
                        // send_flag_to_up(FLAG_GRAB_KFS_FRONT_HIGH_KEEP,0);
                        climb_cnt++;
                        //g_robot_ctx.path_inited = false;
                        // send_flag_to_up(CHASSIS_VACUMM_OPEN,0);
                        // send_flag_to_up(XIAOMI_SLIDER_VACUMM_OPEN,0);
                        // if (g_motor_list[DM_FRONT_LEFT_G].set_speed!=NULL && g_motor_list[DM_FRONT_RIGHT_G].set_speed!=NULL)
                        // {
                        //     g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G],0.0f);
                        //     g_motor_list[DM_FRONT_RIGHT_G].set_speed(&g_motor_list[DM_FRONT_RIGHT_G],0.0f);
                        // }
                        // g_robot_ctx.current_top_state=1;
                        button2_flag=1;
                    }
                }else
                {
                    button2_flag=0;
                }
                //按键3
                if (rc_engineer_data.button3 == 1)
                {
                    if (button3_flag==0)
                    {
                        // if (rc_engineer_data.test_mode==CLIMB_MODE)
                        // {
                        //     climb_cnt++;
                        // }
                        // else if (rc_engineer_data.test_mode==DOWN_MODE)
                        // {
                        //     down_cnt++;
                        // }
                        //climb_test_cnt=1;
                        //PID_Init();
                        MF_flag++;
                        MC_flag++;
                        CF_flag++;

                        button3_flag=1;
                    }
                }
                else
                {
                    button3_flag=0;
                }
                //按键4
                if (rc_engineer_data.button4 == 1)
                {
                    if (button4_flag==0)
                    {
                        //send_flag_to_up(FLAG_GRIPPER,1);
                        //down_cnt++;
                        //send_flag_to_up(FLAG_GRIPPER,1);
                        //if (rc_engineer_data.)down_cnt++;
                        // valve_state=!valve_state;
                        // HAL_GPIO_WritePin(valve_port,valve_pin_l,valve_state);
                        // HAL_GPIO_WritePin(valve_port,valve_pin_r,valve_state);
                        // PID_Init();
                        // climb_cnt=0;
                        // climb_test_cnt=0;//climb_test_cnt=1-climb_test_cnt;
                        // current_climb_state=0;
                        // current_down_state=0;
                        MF_flag--;
                        MC_flag--;
                        CF_flag--;
                        button4_flag=1;
                    }
                }else
                {
                    button4_flag=0;
                }
                //按键5
                if (rc_engineer_data.button5 == 1)
                {
                    if (button5_flag==0)
                    {
                        send_flag_to_up(FLAG_GRIPPER,0);
                        // Motor_StartSmoothGotoMIT(XIAOMI_MOTOR1_G, 0.0f, 10.0f, 50.0f, 1.0f, 0.0f);
                        // Motor_StartSmoothGotoMIT(XIAOMI_MOTOR2_G, 0.0f, 10.0f, 50.0f, 1.0f, 0.0f);
                        // Motor_StartSmoothGotoMIT(UNITREE_GO_M8010_6_MOTOR1_G, 0.0f, 10.0f, 0.05f, 0.01f, 0.0f);
                        // Motor_StartSmoothGotoMIT(UNITREE_GO_M8010_6_MOTOR2_G, 0.0f, 10.0f, 0.05f, 0.01f, 0.0f);
                        button5_flag=1;
                    }
                }else
                {
                    button5_flag=0;
                }

                if (rc_engineer_data.button6 == 1)
                {

                    // 按钮3被按下，一起抬升
                    //Change_dji_loc(6,back_up);
                    //Change_dji_loc(4,-front_up2);
                    //Change_dji_loc(5,front_up2);
                    // Change_dji_loc(DJI_M_CLIMB_LF,-front_up);
                    // Change_dji_loc(DJI_M_CLIMB_RF,front_up);
                    // Change_dji_loc(DJI_M_CLIMB_LB,0);
                    // Change_dji_loc(DJI_M_CLIMB_RB,0);
                }
            }
            else
            {
                // 如果获取数据失败（互斥量争夺失败），可以考虑错误处理或跳过本次循环
                // rc_engineer_data.vx*=0.9;
                // rc_engineer_data.vy*=0.9;
                // rc_engineer_data.vw*=0.9;
                // cha_remote(rc_engineer_data.vx,
                //            rc_engineer_data.vy,
                //            rc_engineer_data.vw);
                cha_remote(0,0,0);
            }
        }
        osDelay(CHASSIS_TASK_PERIOD);
    }
    /* USER CODE END StartTask_chassis */
}
