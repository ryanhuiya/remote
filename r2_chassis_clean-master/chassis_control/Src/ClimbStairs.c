//
// Created by lcf on 2025/12/1.
//

#include "../Inc/ClimbStairs.h"
#include <stdlib.h>
#include "gpio.h"
#include "chassis_driver.h"
#include "locator_driver.h"
#include "chassis_path.h"
#include "chassis_pid.h"
#include "path_plan.h"
#include "debug.h"
#include "Hfsm.h"
#include "lift_walk_controller.h"

#define PI 3.1415926f
#define CLIMB_TWO_PI (2.0f * PI)
#define CLIMB_UNITREE_MOTOR_RAD_PER_ARM_RAD 1.5f
#define CLIMB_LIFT_TARGET_HEIGHT_MM 199.0f
#define CLIMB_LIFT_APPROACH_HEIGHT_MM 0.0f
#define CLIMB_LIFT_FORWARD_MM_S 200.0f
#define CLIMB_LIFT_START_HEIGHT_MM 0.0f
#define CLIMB_LIFT_DONE_TOLERANCE_MM 2.0f
#define CLIMB_LIFT_DT_S 0.01f
#define CLIMB_FRONT_ARM_DEPLOY_FORWARD_MM_S CLIMB_LIFT_FORWARD_MM_S
#define CLIMB_FRONT_ARM_DEPLOY_LEFT_OFFSET_RAD 3.3117126f   //初始抬升了0.5
#define CLIMB_FRONT_ARM_DEPLOY_RIGHT_OFFSET_RAD 3.3117126f
#define CLIMB_FRONT_ARM_HOME_LEFT_RAD 0.5f
#define CLIMB_FRONT_ARM_HOME_RIGHT_RAD 0.5f
#define CLIMB_FRONT_ARM_MOVE_MAX_RAD_S 10.0f
#define CLIMB_FRONT_ARM_DONE_TOLERANCE_RAD 0.08f
#define CLIMB_FRONT_ARM_DONE_SPEED_RAD_S 0.08f
#define CLIMB_FRONT_ARM_KP 0.08f
#define CLIMB_FRONT_ARM_KD 0.01f
#define CLIMB_FRONT_ARM_TORQUE_FF 0.1f
#define CLIMB_REAR_SLIDER_DONE_TOLERANCE_RAD 0.05f
#define CLIMB_FRONT_WHEEL_RADIUS_MM 41.5f
#define CLIMB_FRONT_WHEEL_MOTOR_RAD_PER_WHEEL_RAD (74.0f / 24.0f)
#define CLIMB_REAR_WHEEL_RADIUS_MM 60.0f
#define  ForestEdge 100  //  梅林边界
int climb_cnt = 0;
int down_cnt = 0;
volatile uint8_t climb_stair_flag = 0;
volatile uint8_t down_stair_flag = 0;
volatile uint8_t rear_photogate_flag = 0;  //检测到物体为0

// pb11 左臂光电，检测到物体为1  用于下楼梯
// pb10 车头光电开关，检测到物体为0  用于上楼梯
// 底盘气缸发送数据为1是张开
// 小米滑轨气缸数据为1是张开

// R2 出发点为原点下台阶坐标
// pos stairs_center[13]={
//     {0,0,0},
//     {2780,3340,400},{1600,3340,200},{400,3340,400},
//     {2780,4540,200},{1600,4540,400},{400,4540,600},
//     {2780,5720,400},{1600,5720,600},{400,5720,400},
//     {2780,6900,200},{1600,6900,400},{400,6900,400}
// };

// 自定义原点下台阶坐标，偏置为 2780，1860
// pos stairs_center[12]={
//     //{0,0,0},
//     {2780,3340,400},{-1180,1480,200},{-2380,1480,400},
//     {2780,4540,200},{1600,4540,400},{400,4540,600},
//     {2780,5720,400},{1600,5720,600},{400,5720,400},
//     {2780,6900,200},{1600,6900,400},{400,6900,400}
// };

//
pos stairs_center[15]={
    //{0,0,0},
    {2690,3350,400},{1490,3350,200},{290,3290,400},
    {2690,4550,200},{1490,4550,400},{290,4490,600},
    {2690,5750,400},{1490,5750,600},{290,5690,400},
    {2690,6950,200},{1490,6950,400},{290,6950,200},
    {2690,8150,0},  {0,0,0},        {290,8150,0}
};

Point_struct entry_point[3] = {{2690,2090},{1490,2090},{290,2090}};

// 状态变量
Climb_State_e current_climb_state = CLIMB_IDLE;
Move_State_e current_move_state = MOVE_IDLE;
Down_State_e current_down_state = DOWN_IDLE;
uint32_t step_start_time = 0; // 用于计时延时步骤

static LiftWalk_Controller_t climb_lift_ctrl;
static LiftWalk_Input_t climb_lift_in;
static uint8_t climb_lift_inited = 0U;
static uint8_t climb_front_arm_move_started = 0U;
static float climb_front_arm_target_rad[LIFT_WALK_SIDE_COUNT] = {0.0f, 0.0f};
static uint8_t down_xiaomi_motor_disabled = 0U;
static uint8_t down_dm_motor_disabled = 0U;

#define DOWN_FORWARD_MM_S CLIMB_FRONT_ARM_DEPLOY_FORWARD_MM_S
#define DOWN_FRONT_ARM_SUPPORT_RAD 4.7123889f      //  pi*3/2

static float ClimbLift_GetMotorSpeed(int motor_index);

static float ClimbLift_GetMotorAngle(int motor_index)
{
    Motor_State_t state;

    if (motor_index < 0 || motor_index >= MOTOR_TOTAL_NUM) {
        return 0.0f;
    }
    if (g_motor_list[motor_index].get_state == NULL) {
        return 0.0f;
    }

    state = g_motor_list[motor_index].get_state(&g_motor_list[motor_index]);
    return state.angle;
}

static float ClimbLift_GetArmAngle(int motor_index)
{
    float arm_angle_rad;

    if (motor_index == UNITREE_GO_M8010_6_MOTOR1_G) {
        arm_angle_rad = -ClimbLift_GetMotorAngle(motor_index) / CLIMB_UNITREE_MOTOR_RAD_PER_ARM_RAD;
    } else if (motor_index == UNITREE_GO_M8010_6_MOTOR2_G) {
        arm_angle_rad = ClimbLift_GetMotorAngle(motor_index) / CLIMB_UNITREE_MOTOR_RAD_PER_ARM_RAD;
    } else {
        return 0.0f;
    }

    while (arm_angle_rad < 0.0f) {
        arm_angle_rad += CLIMB_TWO_PI;
    }
    while (arm_angle_rad >= CLIMB_TWO_PI) {
        arm_angle_rad -= CLIMB_TWO_PI;
    }

    return arm_angle_rad;
}

void Set_OneArmAngle(uint8_t arm_id, float target_angle_rad, int rotate_dir)
{
    int motor_index;
    Motor_State_t state;
    float motor_sign;
    float current_arm_rad;
    float current_round_rad;
    float target_round_rad;
    float target_unwrapped_rad;

    if (arm_id == LIFT_WALK_LEFT) {
        motor_index = UNITREE_GO_M8010_6_MOTOR1_G;
        motor_sign = -1.0f;
    } else if (arm_id == LIFT_WALK_RIGHT) {
        motor_index = UNITREE_GO_M8010_6_MOTOR2_G;
        motor_sign = 1.0f;
    } else {
        return;
    }

    if (motor_index == LIFT_WALK_INVALID_MOTOR) {
        return;
    }
    if (motor_index < 0 || motor_index >= MOTOR_TOTAL_NUM) {
        return;
    }
    if (g_motor_list[motor_index].get_state == NULL) {
        return;
    }

    if (target_angle_rad < 0.0f) {
        target_angle_rad = 0.0f;
    } else if (target_angle_rad > CLIMB_TWO_PI) {
        target_angle_rad = CLIMB_TWO_PI;
    }

    state = g_motor_list[motor_index].get_state(&g_motor_list[motor_index]);
    current_arm_rad = motor_sign * state.angle / CLIMB_UNITREE_MOTOR_RAD_PER_ARM_RAD;

    current_round_rad = current_arm_rad;
    while (current_round_rad < 0.0f) {
        current_round_rad += CLIMB_TWO_PI;
    }
    while (current_round_rad >= CLIMB_TWO_PI) {
        current_round_rad -= CLIMB_TWO_PI;
    }

    target_round_rad = target_angle_rad;
    target_unwrapped_rad = current_arm_rad + (target_round_rad - current_round_rad);

    if (rotate_dir > 0) {
        if (target_unwrapped_rad < current_arm_rad) {
            target_unwrapped_rad += CLIMB_TWO_PI;
        }
    } else if (rotate_dir < 0) {
        if (target_unwrapped_rad > current_arm_rad) {
            target_unwrapped_rad -= CLIMB_TWO_PI;
        }
    } else {
        return;
    }

    Motor_StartSmoothGotoMIT(motor_index,
                             motor_sign * target_unwrapped_rad * CLIMB_UNITREE_MOTOR_RAD_PER_ARM_RAD,
                             CLIMB_FRONT_ARM_MOVE_MAX_RAD_S,
                             CLIMB_FRONT_ARM_KP,
                             CLIMB_FRONT_ARM_KD,
                             CLIMB_FRONT_ARM_TORQUE_FF);
}

static float ClimbLift_GetMotorSpeed(int motor_index)
{
    Motor_State_t state;

    if (motor_index < 0 || motor_index >= MOTOR_TOTAL_NUM) {
        return 0.0f;
    }
    if (g_motor_list[motor_index].get_state == NULL) {
        return 0.0f;
    }

    state = g_motor_list[motor_index].get_state(&g_motor_list[motor_index]);
    return state.speed;
}

static void ClimbFrontWheel_SetLinearSpeed(float vy_mm_s)
{
    float front_motor_rad_s = (vy_mm_s / CLIMB_FRONT_WHEEL_RADIUS_MM) *
                              CLIMB_FRONT_WHEEL_MOTOR_RAD_PER_WHEEL_RAD;

    if (g_motor_list[DM_FRONT_LEFT_G].set_speed != NULL) {
        g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G], front_motor_rad_s);
    }
    if (g_motor_list[DM_FRONT_RIGHT_G].set_speed != NULL) {
        g_motor_list[DM_FRONT_RIGHT_G].set_speed(&g_motor_list[DM_FRONT_RIGHT_G], front_motor_rad_s);
    }
}

static void ClimbFrontWheel_SetClimbForwardSpeed(float vy_mm_s)
{
    float front_motor_rad_s = (vy_mm_s / CLIMB_FRONT_WHEEL_RADIUS_MM) *
                              CLIMB_FRONT_WHEEL_MOTOR_RAD_PER_WHEEL_RAD;

    if (g_motor_list[DM_FRONT_LEFT_G].set_speed != NULL) {
        g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G], front_motor_rad_s);
    }
    if (g_motor_list[DM_FRONT_RIGHT_G].set_speed != NULL) {
        g_motor_list[DM_FRONT_RIGHT_G].set_speed(&g_motor_list[DM_FRONT_RIGHT_G], -front_motor_rad_s);
    }
}

static float ClimbArm_AngleError(float current_rad, float target_rad)
{
    float err = current_rad - target_rad;

    while (err > PI) {
        err -= CLIMB_TWO_PI;
    }
    while (err < -PI) {
        err += CLIMB_TWO_PI;
    }

    return fabsf(err);
}

static bool ClimbFrontArm_IsTargetReached(void)
{
    float left_err = ClimbArm_AngleError(ClimbLift_GetArmAngle(UNITREE_GO_M8010_6_MOTOR1_G),
                                         climb_front_arm_target_rad[LIFT_WALK_LEFT]);
    float right_err = ClimbArm_AngleError(ClimbLift_GetArmAngle(UNITREE_GO_M8010_6_MOTOR2_G),
                                          climb_front_arm_target_rad[LIFT_WALK_RIGHT]);
    float left_speed = fabsf(ClimbLift_GetMotorSpeed(UNITREE_GO_M8010_6_MOTOR1_G));
    float right_speed = fabsf(ClimbLift_GetMotorSpeed(UNITREE_GO_M8010_6_MOTOR2_G));

    return left_err <= CLIMB_FRONT_ARM_DONE_TOLERANCE_RAD &&
           right_err <= CLIMB_FRONT_ARM_DONE_TOLERANCE_RAD &&
           left_speed <= CLIMB_FRONT_ARM_DONE_SPEED_RAD_S &&
           right_speed <= CLIMB_FRONT_ARM_DONE_SPEED_RAD_S;
}

static void DownStairs_DisableXiaomiOnce(void)
{
    if (down_xiaomi_motor_disabled != 0U) {
        return;
    }

    Motor_Stop(XIAOMI_MOTOR1_G, 0U);
    Motor_Stop(XIAOMI_MOTOR2_G, 0U);
    down_xiaomi_motor_disabled = 1U;
}

static void DownStairs_DisableDamiaoOnce(void)
{
    if (down_dm_motor_disabled != 0U) {
        return;
    }

    Motor_Stop(DM_FRONT_LEFT_G, 0U);
    Motor_Stop(DM_FRONT_RIGHT_G, 0U);
    down_dm_motor_disabled = 1U;
}

static void DownStairs_EnableXiaomiAndDamiao(void)
{
    Motor_Enable(XIAOMI_MOTOR1_G);
    Motor_Enable(XIAOMI_MOTOR2_G);
    Motor_Enable(DM_FRONT_LEFT_G);
    Motor_Enable(DM_FRONT_RIGHT_G);

    down_xiaomi_motor_disabled = 0U;
    down_dm_motor_disabled = 0U;
}

static void ClimbLift_InitOnce(void)
{
    LiftWalk_Config_t cfg;

    if (climb_lift_inited != 0U) {
        return;
    }

    LiftWalk_DefaultConfig(&cfg);

    Motor_Enable(cfg.xiaomi_slider_motor[LIFT_WALK_LEFT]);
    Motor_Enable(cfg.xiaomi_slider_motor[LIFT_WALK_RIGHT]);

    cfg.slider_zero_rad[LIFT_WALK_LEFT] =
        ClimbLift_GetMotorAngle(cfg.xiaomi_slider_motor[LIFT_WALK_LEFT]);
    cfg.slider_zero_rad[LIFT_WALK_RIGHT] =
        ClimbLift_GetMotorAngle(cfg.xiaomi_slider_motor[LIFT_WALK_RIGHT]);
    cfg.arm_motor_zero_rad[LIFT_WALK_LEFT] =
        ClimbLift_GetMotorAngle(cfg.unitree_arm_motor[LIFT_WALK_LEFT]);
    cfg.arm_motor_zero_rad[LIFT_WALK_RIGHT] =
        ClimbLift_GetMotorAngle(cfg.unitree_arm_motor[LIFT_WALK_RIGHT]);

    /* First climb integration: lift four corners equally without IMU correction. */
    cfg.roll_kp = 0.0f;
    cfg.roll_ki = 0.0f;
    cfg.roll_kd = 0.0f;
    cfg.pitch_kp = 0.0f;
    cfg.pitch_ki = 0.0f;
    cfg.pitch_kd = 0.0f;
    cfg.yaw_kp = 0.0f;
    cfg.yaw_kd = 0.0f;

    LiftWalk_Init(&climb_lift_ctrl, &cfg);
    climb_lift_inited = 1U;
}

static void ClimbLift_Reset(void)
{
    if (climb_lift_inited != 0U) {
        LiftWalk_Stop(&climb_lift_ctrl);
    }
    climb_lift_inited = 0U;
}

uint8_t ClimbLift_RunStep(void)
{
    ClimbLift_InitOnce();

    climb_lift_in.vx_mm_s = 0.0f;
    climb_lift_in.vy_mm_s = CLIMB_LIFT_FORWARD_MM_S;
    climb_lift_in.target_height_mm = CLIMB_LIFT_TARGET_HEIGHT_MM;

    climb_lift_in.roll_rad = 0.0f;
    climb_lift_in.pitch_rad = 0.0f;
    climb_lift_in.yaw_rad = 0.0f;
    climb_lift_in.yaw_ref_rad = 0.0f;
    climb_lift_in.roll_rate_rad_s = 0.0f;
    climb_lift_in.pitch_rate_rad_s = 0.0f;
    climb_lift_in.yaw_rate_rad_s = 0.0f;

    climb_lift_in.dt_s = CLIMB_LIFT_DT_S;
    climb_lift_in.enable_motor_output = 1U;

    return LiftWalk_RunLiftAction(&climb_lift_ctrl,
                                  &climb_lift_in,
                                  CLIMB_LIFT_FORWARD_MM_S,
                                  CLIMB_LIFT_START_HEIGHT_MM,
                                  CLIMB_LIFT_DONE_TOLERANCE_MM);
}

void ClimbLift_Stop(void)
{
    LiftWalk_Stop(&climb_lift_ctrl);
}

static void ClimbLift_UpdateTarget(float target_height_mm, float vy_mm_s)
{
    if (climb_lift_inited == 0U) {
        return;
    }

    climb_lift_in.vx_mm_s = 0.0f;
    climb_lift_in.vy_mm_s = vy_mm_s;
    climb_lift_in.target_height_mm = target_height_mm;

    climb_lift_in.roll_rad = 0.0f;
    climb_lift_in.pitch_rad = 0.0f;
    climb_lift_in.yaw_rad = 0.0f;
    climb_lift_in.yaw_ref_rad = 0.0f;
    climb_lift_in.roll_rate_rad_s = 0.0f;
    climb_lift_in.pitch_rate_rad_s = 0.0f;
    climb_lift_in.yaw_rate_rad_s = 0.0f;

    climb_lift_in.dt_s = CLIMB_LIFT_DT_S;
    climb_lift_in.enable_motor_output = 1U;

    (void)LiftWalk_Update(&climb_lift_ctrl, &climb_lift_in);
}

bool is_motor_cplt(int motor_id,int dis)
{
    return abs(Get_dji_information(motor_id).total_angle-dis)<100;
}
//距离转换为编码数
int DisToEncoder(float dis,int motor_id)
{
    float reduction_ratio[5]={19};//电机减速比
    float gear_ratio[5]={1};//电机传动比
    float fix_k[5]={1};//修正系数

    return (int)(dis*reduction_ratio[motor_id]*gear_ratio[motor_id]*fix_k[motor_id]);
}

void motor_move(int encoder_counts,int motor_id)
{
    int lower_lim[5]={};
    int upper_lim[5]={};
    //int now_loc=Get_dji_information(motor_id).angle;
    if (encoder_counts<lower_lim[motor_id]) encoder_counts=lower_lim[motor_id];
    if (encoder_counts>upper_lim[motor_id]) encoder_counts=upper_lim[motor_id];
    int send_loc=encoder_counts;
    Change_dji_loc(motor_id,send_loc);
}

// 判断上楼梯时是否走到台阶中心边缘，用于判断是否需要把后轮升上去
bool is_on_stair_edge(int stair_id,int face)
{
    int center_threshold=20;//距离中心轴线的偏置阈值，单位mm
    int edge_threshold=50;//距离台阶边缘的阈值，单位mm

    switch (face)
    {
        case 0://之前590
            if ( fabsf(lcResult.y-stairs_center[stair_id].y+290)<edge_threshold) return true;
            break;
        case 1:
            if (fabsf(lcResult.x-stairs_center[stair_id].x+290)<edge_threshold) return true;
            break;
        case 2:
            if (fabsf(lcResult.x-stairs_center[stair_id].x-290)<edge_threshold) return true;
            break;
        case 3:
            if (fabsf(lcResult.y-stairs_center[stair_id].y-290)<edge_threshold) return true;
            break;
        default:
            return false;
    }
    return false;
}

//判断上楼梯时是否走到台阶中心
bool is_on_stair_center(int stair_id)
{
    int center_threshold=20;//距离中心轴线的偏置阈值，单位mm

    if (fabsf(lcResult.x-stairs_center[stair_id].x)<center_threshold && fabsf(lcResult.y-stairs_center[stair_id].y)<center_threshold)
        return true;
    else return false;
}

//获得台阶边缘坐标,用于上台阶前靠近台阶边缘
Point_struct get_stair_edge(int stair_id,int face)
{
    Point_struct end_point;
    switch (face)
    {
    case 0:
        end_point.x = stairs_center[stair_id].x;
        end_point.y = stairs_center[stair_id].y - (590+250);
        break;
    case 1:
        end_point.x = stairs_center[stair_id].x - (590+250);
        end_point.y = stairs_center[stair_id].y;
        break;
    case 2:
        end_point.x = stairs_center[stair_id].x + (590+250);
        end_point.y = stairs_center[stair_id].y;
        break;
    case 3:
        end_point.x = stairs_center[stair_id].x;
        end_point.y = stairs_center[stair_id].y + (590+250);
        break;
    default:
        end_point.x = lcResult.x;
        end_point.y = lcResult.y;
    }
    return end_point;
}

// 朝向角对应角度
float face_angle(int face)
{
    float tmp=0.0f;
    if (face==0) tmp=0.0f;//往y轴正方向上楼梯
    else if (face==1) tmp=-1.57079632679f;//往x轴正方向上楼梯
    else if (face==2) tmp=1.57079632679f;//往x轴负方向上楼梯
    else if (face==3) tmp= 3.14159265359f;//往y轴负方向上楼梯
    return tmp;
}

// 获取对应朝向
int get_face(int curr_id, int target_id)
{
    int face = 0;
    int curr_r=curr_id/COLS,curr_c=curr_id%COLS;
    int target_r=target_id/COLS,target_c=target_id%COLS;
    if (curr_id == ENTRY_NODE || target_id == EXIT_NODE)  face = 0;
    else if (curr_r-target_r==1&&curr_c-target_c==0) {
        face = 3;
    }else if (curr_r-target_r==-1&&curr_c-target_c==0) {
        face = 0;
    }else if (curr_r-target_r==0&&curr_c-target_c==-1) {
        face = 2;
    }else if (curr_r-target_r==0&&curr_c-target_c==1) {
        face = 1;
    }
    return face;
}

// 运动靠近目标点
void move_approach(Point_struct now_point,Point_struct end_point,float now_pos,float vr)
{
    vec2 adjust_spd_world = PID_Approaching_Calculate(&chassis_kaojin_pid, now_point, end_point);
    // 速度转换到车身局部坐标系
    vec2 spd_local_temp = change_world_to_local(adjust_spd_world, now_pos);
    const float close_limit = 1000.0f;
    float max_spd=spd_local_temp.x>spd_local_temp.y?spd_local_temp.x:spd_local_temp.y;
    float min_spd=spd_local_temp.x<spd_local_temp.y?spd_local_temp.x:spd_local_temp.y;
    float rating=1.0;
    if (max_spd>close_limit) rating=close_limit/max_spd;
    if (min_spd<-close_limit) rating=-close_limit/min_spd;

    spd_local_temp.x*=rating;
    spd_local_temp.y*=rating;
    //RTT_Printf("vx:%f,vy:%f\n",spd_local_temp.x, spd_local_temp.y);
    cha_remote(spd_local_temp.x, spd_local_temp.y, vr); // 输出末端调整速度
    //RTT_Printf("spdx=%f, spdy=%f, vr=%f\n", spd_local_temp.x, spd_local_temp.y, vr);
}

// 移动回方格中心
int Move_back_to_Center(int stair_id)
{
    Point_struct now_point = {lcResult.x, lcResult.y}; // 机器人当前坐标点
    Point_struct end_point = {stairs_center[stair_id].x,stairs_center[stair_id].y};
    if (is_on_stair_center((stair_id))) {
        cha_remote(0,0,0);
        return 1;
    }else {
        move_approach(now_point,end_point,lcResult.r,0);
    }
    return 0;
}

// 爬楼梯的函数，高度200mm
/**
 * @brief 新电机组爬楼控制函数
 * @return int 状态反馈：0-正在爬升，1-爬升完成并到位
 */
int ClimbStairs(int curr_id, int stair_id)
{
    int face = get_face(curr_id, stair_id);

    if (current_climb_state == CLIMB_IDLE)
    {
        climb_stair_flag = 0;
        ClimbLift_Reset();
        send_flag_to_up(CHASSIS_VACUMM_OPEN,0);
        cha_remote(0.0f, 0.0f, 0.0f);
        climb_front_arm_move_started = 0U;
        current_climb_state = CLIMB_STEP1_FRONT_ARM_DEPLOY;
        return 0;
    }

    switch (current_climb_state)
    {
        case CLIMB_IDLE:
        {
            cha_remote(0.0f, 0.0f, 0.0f);
            break;
        }
        //第一步让宇树小臂朝前
        case CLIMB_STEP1_FRONT_ARM_DEPLOY:
        {
            float vr = PID_Angle_Calculate(&chassis_yaw_pid, face_angle(face), lcResult.r);
            float left_err;
            float right_err;
            float left_speed;
            float right_speed;

            //车头方向摆正
            if (fabsf(lcResult.r-face_angle(face))<=0.05f)
            {
                g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G], CLIMB_FRONT_ARM_DEPLOY_FORWARD_MM_S / CLIMB_FRONT_WHEEL_RADIUS_MM * CLIMB_FRONT_WHEEL_MOTOR_RAD_PER_WHEEL_RAD);
                g_motor_list[DM_FRONT_RIGHT_G].set_speed(&g_motor_list[DM_FRONT_RIGHT_G], -CLIMB_FRONT_ARM_DEPLOY_FORWARD_MM_S / CLIMB_FRONT_WHEEL_RADIUS_MM * CLIMB_FRONT_WHEEL_MOTOR_RAD_PER_WHEEL_RAD);
                cha_remote(0.0f, CLIMB_FRONT_ARM_DEPLOY_FORWARD_MM_S, vr);
                if (climb_front_arm_move_started == 0U) {
                    climb_front_arm_target_rad[LIFT_WALK_LEFT] =
                        CLIMB_FRONT_ARM_DEPLOY_LEFT_OFFSET_RAD;
                    climb_front_arm_target_rad[LIFT_WALK_RIGHT] =
                        CLIMB_FRONT_ARM_DEPLOY_RIGHT_OFFSET_RAD;

                    Set_OneArmAngle(LIFT_WALK_LEFT, climb_front_arm_target_rad[LIFT_WALK_LEFT], 1);
                    Set_OneArmAngle(LIFT_WALK_RIGHT, climb_front_arm_target_rad[LIFT_WALK_RIGHT], 1);
                    climb_front_arm_move_started = 1U;
                }

                left_err = fabsf(ClimbLift_GetArmAngle(UNITREE_GO_M8010_6_MOTOR1_G) -
                                 climb_front_arm_target_rad[LIFT_WALK_LEFT]);
                right_err = fabsf(ClimbLift_GetArmAngle(UNITREE_GO_M8010_6_MOTOR2_G) -
                                  climb_front_arm_target_rad[LIFT_WALK_RIGHT]);
                left_speed = fabsf(ClimbLift_GetMotorSpeed(UNITREE_GO_M8010_6_MOTOR1_G));
                right_speed = fabsf(ClimbLift_GetMotorSpeed(UNITREE_GO_M8010_6_MOTOR2_G));

                if (left_err <= CLIMB_FRONT_ARM_DONE_TOLERANCE_RAD &&
                    right_err <= CLIMB_FRONT_ARM_DONE_TOLERANCE_RAD &&
                    left_speed <= CLIMB_FRONT_ARM_DONE_SPEED_RAD_S &&
                    right_speed <= CLIMB_FRONT_ARM_DONE_SPEED_RAD_S) {
                    ClimbLift_Reset();
                    //cha_remote(0.0f, 0.0f, 0.0f);
                    //(void)ClimbLift_RunStep();
                    // climb_front_arm_move_started = 0U;
                    // if (climb_cnt==1)
                    current_climb_state = CLIMB_STEP2_LIFT_AND_FORWARD;
                }
            //ClimbFrontWheel_SetLinearSpeed(CLIMB_FRONT_ARM_DEPLOY_FORWARD_MM_S);
            }
            else
            {
                cha_remote(0.0f, 0.0f, vr);
            }
            break;
        }
        //第二步让宇树竖直往下，抬升底盘，繼續往前走直到走到臺階邊緣
        case CLIMB_STEP2_LIFT_AND_FORWARD:
        {
            //在这里把中间的导轮弹出
            if (ClimbLift_RunStep() != 0U) {
                ClimbLift_UpdateTarget(CLIMB_LIFT_TARGET_HEIGHT_MM, CLIMB_LIFT_FORWARD_MM_S);
                // if (is_on_stair_edge(stair_id, face)||climb_cnt==2||climb_stair_flag==1)
                if (!HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_10)){
                    climb_front_arm_move_started = 0U;
                    current_climb_state = CLIMB_STEP3_FRONT_ARM_RETRACT;
                }
            }

            break;
        }
        //第三步宇樹小臂收回并让底盘四轮往前
        case CLIMB_STEP3_FRONT_ARM_RETRACT:
        {
            float left_err;
            float right_err;
            float left_speed;
            float right_speed;

            cha_remote(0.0f, CLIMB_LIFT_FORWARD_MM_S, 0.0f);
            //这里让宇树小臂支起来
            if (climb_front_arm_move_started == 0U) {
                climb_front_arm_target_rad[LIFT_WALK_LEFT] = 0.0f;
                    //CLIMB_FRONT_ARM_HOME_LEFT_RAD;
                climb_front_arm_target_rad[LIFT_WALK_RIGHT] = 0.0f;
                    //CLIMB_FRONT_ARM_HOME_RIGHT_RAD;

                Set_OneArmAngle(LIFT_WALK_LEFT, climb_front_arm_target_rad[LIFT_WALK_LEFT], 1);
                Set_OneArmAngle(LIFT_WALK_RIGHT, climb_front_arm_target_rad[LIFT_WALK_RIGHT], 1);
                send_flag_to_up(CHASSIS_VACUMM_OPEN,1);
                climb_front_arm_move_started = 1U;
            }

            // left_err = fabsf(ClimbLift_GetArmAngle(UNITREE_GO_M8010_6_MOTOR1_G) -
            //                  climb_front_arm_target_rad[LIFT_WALK_LEFT]);
            // right_err = fabsf(ClimbLift_GetArmAngle(UNITREE_GO_M8010_6_MOTOR2_G) -
            //                   climb_front_arm_target_rad[LIFT_WALK_RIGHT]);
            // left_speed = fabsf(ClimbLift_GetMotorSpeed(UNITREE_GO_M8010_6_MOTOR1_G));
            // right_speed = fabsf(ClimbLift_GetMotorSpeed(UNITREE_GO_M8010_6_MOTOR2_G));
            // RTT_Printf("left_err=%f  right_err=%f\r",left_err,right_err);
            // if (left_err <= CLIMB_FRONT_ARM_DONE_TOLERANCE_RAD &&
            //     right_err <= CLIMB_FRONT_ARM_DONE_TOLERANCE_RAD &&
            //     left_speed <= CLIMB_FRONT_ARM_DONE_SPEED_RAD_S &&
            //     right_speed <= CLIMB_FRONT_ARM_DONE_SPEED_RAD_S) {
            //
            //     // g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G], 0.0f);
            //     // g_motor_list[DM_FRONT_RIGHT_G].set_speed(&g_motor_list[DM_FRONT_RIGHT_G], 0.0f);
            //
            //
            // }
            // if (climb_cnt==3)
            if (rear_photogate_flag == 0)
            {
                climb_front_arm_move_started = 0U;
                current_climb_state = CLIMB_STEP4_REAR_SLIDER_RETRACT;
            }
            break;
        }
        case CLIMB_STEP4_REAR_SLIDER_RETRACT:
        //第四步把后侧小米升回去
        {
            float left_err;
            float right_err;

            cha_remote(0.0f, CLIMB_LIFT_FORWARD_MM_S, 0.0f);

            g_motor_list[XIAOMI_MOTOR1_G].set_position(&g_motor_list[XIAOMI_MOTOR1_G], 0.0f, 10.0f);
            g_motor_list[XIAOMI_MOTOR2_G].set_position(&g_motor_list[XIAOMI_MOTOR2_G], 0.0f, 10.0f);

            left_err = fabsf(ClimbLift_GetMotorAngle(XIAOMI_MOTOR1_G));
            right_err = fabsf(ClimbLift_GetMotorAngle(XIAOMI_MOTOR2_G));

            if (left_err <= CLIMB_REAR_SLIDER_DONE_TOLERANCE_RAD &&
                right_err <= CLIMB_REAR_SLIDER_DONE_TOLERANCE_RAD) {
                g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G], 0.0f);
                g_motor_list[DM_FRONT_RIGHT_G].set_speed(&g_motor_list[DM_FRONT_RIGHT_G], 0.0f);

                current_climb_state = CLIMB_STEP5_CENTER_FORWARD;
            }
            break;
        }
        //第五步继续移动至台阶中心停止
        case CLIMB_STEP5_CENTER_FORWARD:
        {
            g_motor_list[DM_FRONT_LEFT_G].set_speed(&g_motor_list[DM_FRONT_LEFT_G], 0.0f);
            g_motor_list[DM_FRONT_RIGHT_G].set_speed(&g_motor_list[DM_FRONT_RIGHT_G], 0.0f);
            if (is_on_stair_center(stair_id)||climb_cnt==1) {

                cha_remote(0.0f, 0.0f, 0.0f);
                if (climb_front_arm_move_started == 0U) {
                    climb_front_arm_target_rad[LIFT_WALK_LEFT] =
                    CLIMB_FRONT_ARM_HOME_LEFT_RAD;
                    climb_front_arm_target_rad[LIFT_WALK_RIGHT] =
                    CLIMB_FRONT_ARM_HOME_RIGHT_RAD;

                    Set_OneArmAngle(LIFT_WALK_LEFT, climb_front_arm_target_rad[LIFT_WALK_LEFT], 1);
                    Set_OneArmAngle(LIFT_WALK_RIGHT, climb_front_arm_target_rad[LIFT_WALK_RIGHT], 1);
                    climb_front_arm_move_started = 1U;
                }
                current_climb_state = CLIMB_COMPLETE;
            } else {
                Point_struct now_point = {lcResult.x, lcResult.y}; // 机器人当前坐标点
                float now_pos = lcResult.r;                        // 机器人当前朝向角
                Point_struct end_point ={stairs_center[stair_id].x,stairs_center[stair_id].y};
                float vr = PID_Angle_Calculate(&chassis_yaw_pid, face_angle(face), now_pos);
                move_approach(now_point,end_point,now_pos,vr);
            }
            break;
        }

        case CLIMB_COMPLETE:
        {
            send_flag_to_up(CHASSIS_VACUMM_OPEN,0);
            climb_stair_flag = 0;
            ClimbLift_Reset();
            cha_remote(0.0f, 0.0f, 0.0f);
            climb_front_arm_move_started = 0U;
            current_climb_state = CLIMB_IDLE;
            climb_cnt = 0;
            return 1;
        }

        default:
            climb_stair_flag = 0;
            ClimbLift_Reset();
            cha_remote(0.0f, 0.0f, 0.0f);
            climb_front_arm_move_started = 0U;
            current_climb_state = CLIMB_IDLE;
            break;
    }

    return 0;
}

// Move_to_Edge behavior selection.
typedef enum
{
    MOVE_EDGE_LIFT_TO_NEXT = 0,
    MOVE_EDGE_FACE_TO_EDGE,
    MOVE_EDGE_HOLD_TO_EDGE
} MoveEdgeMode_e;

static MoveEdgeMode_e MoveToEdge_GetMode(int curr_id, int stair_id)
{
    int height_delta = (int)HEIGHT_MAP[stair_id] - (int)HEIGHT_MAP[curr_id];
    bool target_is_next_stair = (stair_id == g_robot_ctx.target_stair_id);
    bool target_is_entry_grab = (curr_id == ENTRY_NODE &&
                                 g_robot_ctx.plan.entry_grab == 1 &&
                                 (stair_id == 0 || stair_id == 2));

    if (target_is_next_stair && height_delta == 200) {
        return MOVE_EDGE_LIFT_TO_NEXT;
    }

    if ((target_is_next_stair && height_delta == -200) || target_is_entry_grab) {
        return MOVE_EDGE_FACE_TO_EDGE;
    }

    return MOVE_EDGE_HOLD_TO_EDGE;
}

//控制R2走向台阶边缘
/**
 * @brief 移动到目标格子边缘控制函数
 * @return int 状态反馈：0-正在移动，1-到位
 */
int Move_to_Edge(int curr_id, int stair_id)
{
    int face = get_face(curr_id,stair_id);
    MoveEdgeMode_e mode = MoveToEdge_GetMode(curr_id, stair_id);
    static float hold_angle_rad = 0.0f;

    if (current_move_state == MOVE_IDLE)
    {
        hold_angle_rad = lcResult.r;
        if (mode == MOVE_EDGE_LIFT_TO_NEXT) {
            climb_stair_flag = 0;
            ClimbLift_Reset();
            send_flag_to_up(CHASSIS_VACUMM_OPEN,0);
            cha_remote(0.0f, 0.0f, 0.0f);
            climb_front_arm_move_started = 0U;
            current_move_state = MOVE_STEP1_FRONT_UP;
        } else {
            current_move_state = MOVE_STEP2_BASE_FORWARD;
        }
        return 0;
    }

    switch (current_move_state)
    {
        case MOVE_IDLE:
        {
            break;
        }

        case MOVE_STEP1_FRONT_UP:
        {
            float now_pos = lcResult.r;
            float vr = PID_Angle_Calculate(&chassis_yaw_pid, face_angle(face), now_pos);

            if (mode != MOVE_EDGE_LIFT_TO_NEXT) {
                current_move_state = MOVE_STEP2_BASE_FORWARD;
                break;
            }

            if (fabsf(lcResult.r-face_angle(face))<=0.05f)
            {
                ClimbFrontWheel_SetClimbForwardSpeed(CLIMB_FRONT_ARM_DEPLOY_FORWARD_MM_S);
                cha_remote(0.0f, CLIMB_FRONT_ARM_DEPLOY_FORWARD_MM_S, vr);
                if (climb_front_arm_move_started == 0U) {
                    climb_front_arm_target_rad[LIFT_WALK_LEFT] =
                        CLIMB_FRONT_ARM_DEPLOY_LEFT_OFFSET_RAD;
                    climb_front_arm_target_rad[LIFT_WALK_RIGHT] =
                        CLIMB_FRONT_ARM_DEPLOY_RIGHT_OFFSET_RAD;

                    Set_OneArmAngle(LIFT_WALK_LEFT, climb_front_arm_target_rad[LIFT_WALK_LEFT], 1);
                    Set_OneArmAngle(LIFT_WALK_RIGHT, climb_front_arm_target_rad[LIFT_WALK_RIGHT], 1);
                    climb_front_arm_move_started = 1U;
                }

                if (ClimbFrontArm_IsTargetReached()) {
                    ClimbLift_Reset();
                    current_move_state = MOVE_STEP2_BASE_FORWARD;
                }
            }
            else
            {
                cha_remote(0.0f, 0.0f, vr);
            }
            break;
        }

        case MOVE_STEP2_BASE_FORWARD:
        {
            if (mode == MOVE_EDGE_LIFT_TO_NEXT) {
                if (ClimbLift_RunStep() != 0U) {
                    ClimbLift_UpdateTarget(CLIMB_LIFT_TARGET_HEIGHT_MM, CLIMB_LIFT_FORWARD_MM_S);
                    if (!HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_10)){
                        climb_front_arm_move_started = 0U;
                        cha_remote(0,0,0);
                        current_climb_state = CLIMB_STEP3_FRONT_ARM_RETRACT;
                        current_move_state = MOVE_COMPLETE;
                    }
                }
            } else if (mode == MOVE_EDGE_FACE_TO_EDGE) {
                float now_pos = lcResult.r;
                Point_struct now_point = {lcResult.x, lcResult.y};
                Point_struct end_point = get_stair_edge(stair_id, face);
                float vr = PID_Angle_Calculate(&chassis_yaw_pid, face_angle(face), now_pos);

                if (fabsf(lcResult.r-face_angle(face))<0.05f)
                {
                    if (is_on_stair_edge(stair_id,face))
                    {
                        Change_dji_loc(DJI_M_CLIMB_RB,0);
                        Change_dji_loc(DJI_M_CLIMB_LB,0);
                        cha_remote(0,0,0);
                        current_move_state = MOVE_COMPLETE;
                    }else
                    {
                        move_approach(now_point,end_point,lcResult.r,vr);
                    }
                }else
                {
                    cha_remote(0, 0, vr);
                }
            } else {
                Point_struct now_point = {lcResult.x, lcResult.y};
                Point_struct end_point = get_stair_edge(stair_id, face);
                float vr = PID_Angle_Calculate(&chassis_yaw_pid, hold_angle_rad, lcResult.r);

                if (is_on_stair_edge(stair_id,face))
                {
                    cha_remote(0,0,0);
                    current_move_state = MOVE_COMPLETE;
                } else {
                    move_approach(now_point,end_point,lcResult.r,vr);
                }
            }
            break;
        }
        case MOVE_COMPLETE:
        {
            current_move_state = MOVE_IDLE;
            climb_cnt = 0;
            return 1;
            break;
        }

        default:
            current_move_state = MOVE_IDLE;
            break;
    }
    return 0;
}


//下楼梯的函数
int DownStairs(int curr_id, int stair_id)
{
    int face = get_face(curr_id, stair_id);

    if (current_down_state == DOWN_IDLE)
    {
        ClimbLift_Reset();
        cha_remote(0.0f, 0.0f, 0.0f);
        ClimbFrontWheel_SetClimbForwardSpeed(0.0f);
        down_xiaomi_motor_disabled = 0U;
        down_dm_motor_disabled = 0U;
        DownStairs_DisableXiaomiOnce();
        climb_front_arm_move_started = 0U;
        current_down_state = DOWN_STEP1_FRONT_ARM_DEPLOY;
        return 0;
    }

    switch (current_down_state)
    {
        case DOWN_IDLE:
        {
            cha_remote(0.0f, 0.0f, 0.0f);
            ClimbFrontWheel_SetClimbForwardSpeed(0.0f);
            break;
        }

        case DOWN_STEP1_FRONT_ARM_DEPLOY:
        {
            float vr = PID_Angle_Calculate(&chassis_yaw_pid, face_angle(face), lcResult.r);

            if (fabsf(lcResult.r - face_angle(face)) < 0.05f) {
                if (climb_front_arm_move_started == 0U) {
                    climb_front_arm_target_rad[LIFT_WALK_LEFT] =
                        CLIMB_FRONT_ARM_DEPLOY_LEFT_OFFSET_RAD;
                    climb_front_arm_target_rad[LIFT_WALK_RIGHT] =
                        CLIMB_FRONT_ARM_DEPLOY_RIGHT_OFFSET_RAD;
                    Set_OneArmAngle(LIFT_WALK_LEFT, climb_front_arm_target_rad[LIFT_WALK_LEFT], 1);
                    Set_OneArmAngle(LIFT_WALK_RIGHT, climb_front_arm_target_rad[LIFT_WALK_RIGHT], 1);
                    climb_front_arm_move_started = 1U;
                }
                if (ClimbFrontArm_IsTargetReached())
                {
                    ClimbFrontWheel_SetClimbForwardSpeed(DOWN_FORWARD_MM_S);
                    cha_remote(0.0f, DOWN_FORWARD_MM_S, vr);
                }
                if ((HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11))) {
                    climb_front_arm_move_started = 0U;
                    current_down_state = DOWN_STEP2_FRONT_ARM_SUPPORT;
                }
            } else {
                ClimbFrontWheel_SetClimbForwardSpeed(0.0f);
                cha_remote(0.0f, 0.0f, vr);
            }
            break;
        }

        case DOWN_STEP2_FRONT_ARM_SUPPORT:
        {
            float vr = PID_Angle_Calculate(&chassis_yaw_pid, face_angle(face), lcResult.r);

            ClimbFrontWheel_SetClimbForwardSpeed(DOWN_FORWARD_MM_S);
            cha_remote(0.0f, DOWN_FORWARD_MM_S, vr);

            if (climb_front_arm_move_started == 0U) {
                climb_front_arm_target_rad[LIFT_WALK_LEFT] = DOWN_FRONT_ARM_SUPPORT_RAD;
                climb_front_arm_target_rad[LIFT_WALK_RIGHT] = DOWN_FRONT_ARM_SUPPORT_RAD;
                Set_OneArmAngle(LIFT_WALK_LEFT, climb_front_arm_target_rad[LIFT_WALK_LEFT], 1);
                Set_OneArmAngle(LIFT_WALK_RIGHT, climb_front_arm_target_rad[LIFT_WALK_RIGHT], 1);
                climb_front_arm_move_started = 1U;
            }

            if ((rear_photogate_flag == 1) &&
                ClimbFrontArm_IsTargetReached()) {
                climb_front_arm_move_started = 0U;
                current_down_state = DOWN_STEP3_FRONT_ARM_REDEPLOY;
            }
            break;
        }

        case DOWN_STEP3_FRONT_ARM_REDEPLOY:
        {
            float vr = PID_Angle_Calculate(&chassis_yaw_pid, face_angle(face), lcResult.r);

            DownStairs_DisableDamiaoOnce();
            cha_remote(0.0f, DOWN_FORWARD_MM_S, vr);

            if (climb_front_arm_move_started == 0U) {
                climb_front_arm_target_rad[LIFT_WALK_LEFT] =
                    CLIMB_FRONT_ARM_DEPLOY_LEFT_OFFSET_RAD+0.08f;
                climb_front_arm_target_rad[LIFT_WALK_RIGHT] =
                    CLIMB_FRONT_ARM_DEPLOY_RIGHT_OFFSET_RAD+0.08f;
                Set_OneArmAngle(LIFT_WALK_LEFT, climb_front_arm_target_rad[LIFT_WALK_LEFT], -1);
                Set_OneArmAngle(LIFT_WALK_RIGHT, climb_front_arm_target_rad[LIFT_WALK_RIGHT], -1);
                climb_front_arm_move_started = 1U;
            }

            if (ClimbFrontArm_IsTargetReached()) {
                climb_front_arm_move_started = 0U;
                current_down_state = DOWN_STEP4_CENTER_FORWARD;

            }
            break;
        }

        case DOWN_STEP4_CENTER_FORWARD:
        {
            if (is_on_stair_center(stair_id) || down_cnt == 1)
            {
                cha_remote(0.0f, 0.0f, 0.0f);
                current_down_state = DOWN_COMPLETE;
            } else {
                Point_struct now_point = {lcResult.x, lcResult.y};
                float now_pos = lcResult.r;
                Point_struct end_point ={stairs_center[stair_id].x, stairs_center[stair_id].y};
                float vr = PID_Angle_Calculate(&chassis_yaw_pid, face_angle(face), now_pos);
                move_approach(now_point, end_point, now_pos, vr);
                //cha_remote(0.0f, DOWN_FORWARD_MM_S, 0.0f);
            }
            break;
        }

        case DOWN_COMPLETE:
        {
            ClimbLift_Reset();
            cha_remote(0.0f, 0.0f, 0.0f);
            ClimbFrontWheel_SetClimbForwardSpeed(0.0f);

            if (climb_front_arm_move_started == 0U) {
                climb_front_arm_target_rad[LIFT_WALK_LEFT] =
                    CLIMB_FRONT_ARM_HOME_LEFT_RAD;
                climb_front_arm_target_rad[LIFT_WALK_RIGHT] =
                    CLIMB_FRONT_ARM_HOME_RIGHT_RAD;
                Set_OneArmAngle(LIFT_WALK_LEFT, climb_front_arm_target_rad[LIFT_WALK_LEFT], -1);
                Set_OneArmAngle(LIFT_WALK_RIGHT, climb_front_arm_target_rad[LIFT_WALK_RIGHT], -1);
                climb_front_arm_move_started = 1U;
            }

            if (!ClimbFrontArm_IsTargetReached()) {
                break;
            }

            DownStairs_EnableXiaomiAndDamiao();
            climb_front_arm_move_started = 0U;
            current_down_state = DOWN_IDLE;
            down_cnt = 0;
            return 1;
        }

        default:
            ClimbLift_Reset();
            cha_remote(0.0f, 0.0f, 0.0f);
            DownStairs_EnableXiaomiAndDamiao();
            ClimbFrontWheel_SetClimbForwardSpeed(0.0f);
            climb_front_arm_move_started = 0U;
            current_down_state = DOWN_IDLE;
            break;
    }

    return 0;
}

#if 0
static int DownStairs_old(int curr_id, int stair_id)
{
    int face = get_face(curr_id,stair_id);
    // 假设按下 rc_engineer_data.button10_is_climb_trigger 是触发一键攀爬的按钮
    if ( current_down_state == DOWN_IDLE)
    {
        // 触发一键攀爬，开始第一步
        //Extend_Cylinder(); // 在开始之前先伸长气缸 (对应原图步骤2)
        current_down_state = DOWN_STEP1_BASE_FORWARD;
    }

    switch (current_down_state)
    {
        case DOWN_IDLE:
        {
            // 保持空闲，等待触发
            Change_dji_loc(DJI_M_CLIMB_LF,-100000);
            Change_dji_loc(DJI_M_CLIMB_RF,100000);
            Change_dji_loc(DJI_M_CLIMB_RB,-100000);
            Change_dji_loc(DJI_M_CLIMB_LB,100000);
            break;
        }

        // --- 步骤 1：底盘向前移动 ---
        case DOWN_STEP1_BASE_FORWARD:
                {
                    // 底盘向前移动，前轮搭在台子上 (原图步骤3)
                    // 计算靠近速度 (世界坐标系)，使用全局靠近PID实例
                    float now_pos = lcResult.r;                        // 机器人当前朝向角
                    float vr = PID_Angle_Calculate(&chassis_yaw_pid,face_angle(face),now_pos);
                    if (fabsf(lcResult.r-face_angle(face))<0.05f)
                    {
                        cha_remote(0,500,vr);
                        if (HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_1)) {
                            RTT_Printf("1111111\n");
                            cha_remote(0,0,0);
                            current_down_state = DOWN_STEP2_FRONT_DOWN;
                        }
                    }else
                    {
                        cha_remote(0, 0, vr);
                    }
                    break;
                }

        // --- 步骤 2：前侧下降 ---
        case DOWN_STEP2_FRONT_DOWN:
        {
            // 前轮抬到200平齐，后轮触地 (原图步骤2 + 原按钮)
            Change_dji_loc(DJI_M_CLIMB_LF,-back_up);
            Change_dji_loc(DJI_M_CLIMB_RF,back_up);
            Change_dji_loc(DJI_M_CLIMB_RB,25000);
            Change_dji_loc(DJI_M_CLIMB_LB,-25000);
            // HAL_GPIO_WritePin(CYLINDER_GPIO_PORT,CYLINDER_PIN1,GPIO_PIN_SET);
            // HAL_GPIO_WritePin(CYLINDER_GPIO_PORT,CYLINDER_PIN2,GPIO_PIN_SET);
            // 判断电机是否到达目标位置 (或等待气缸伸长)
            // 假设我们使用一个简单的延时来等待气缸伸长完成
            // if (is_motor_cplt(DJI_M_CLIMB_LF,-front_up)&&is_motor_cplt(DJI_M_CLIMB_RF,front_up))
            if (is_motor_cplt(DJI_M_CLIMB_LF,-back_up)&&is_motor_cplt(DJI_M_CLIMB_RF,back_up))//&&climb_cnt == 2)
            {
                current_down_state = DOWN_STEP3_REAR_FORWARD;
            }
            break;
        }

        // --- 步骤 3：2006往前走 ---
        case DOWN_STEP3_REAR_FORWARD:
        {
            // 2006推动底盘向前运动，让后轮也上台阶 (原图步骤6 + 原按钮)
            //cha_remote(0,500,0);

            if (HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_10))
            {
                // 停止向前移动
                //cha_remote(0,0,0);

                current_down_state = DOWN_STEP4_DROP_DOWN;
            }
            break;

        }

        // --- 步骤 4：车身下降 ---
        case DOWN_STEP4_DROP_DOWN:
        {
            // 四个3508一起抬升底盘，将车身向上抬 (原按钮)
            // 此处抬升需要一个时间来完成，因为是速度控制或目标位置很远

            // 发送平滑处理后的期望位置
            Change_dji_loc(DJI_M_CLIMB_LF, 0);
            Change_dji_loc(DJI_M_CLIMB_RF, 0);
            Change_dji_loc(DJI_M_CLIMB_LB, climb_front_up);
            Change_dji_loc(DJI_M_CLIMB_RB, -climb_front_up);
            // HAL_GPIO_WritePin(CYLINDER_GPIO_PORT,CYLINDER_PIN1,GPIO_PIN_RESET);
            // HAL_GPIO_WritePin(CYLINDER_GPIO_PORT,CYLINDER_PIN2,GPIO_PIN_RESET);

            if (is_motor_cplt(DJI_M_CLIMB_LF,0)&&is_motor_cplt(DJI_M_CLIMB_RF,0)
                &&is_motor_cplt(DJI_M_CLIMB_LB,climb_front_up)&&is_motor_cplt(DJI_M_CLIMB_RB,-climb_front_up))//&&climb_cnt == 4)
            {
                printf("进入下一步\n");
                current_down_state = DOWN_STEP5_BASE_FORWARD;
            }
            break;
        }

        // --- 步骤 5：电机归位 ---
        case DOWN_STEP5_BASE_FORWARD:
        {
            Point_struct now_point = {lcResult.x, lcResult.y}; // 机器人当前坐标点
            float now_pos = lcResult.r;                        // 机器人当前朝向角
            Point_struct end_point ={stairs_center[stair_id].x,stairs_center[stair_id].y};

            move_approach(now_point,end_point,now_pos,0);

            if (is_on_stair_center(stair_id))
            {
                cha_remote(0,0,0);
                current_down_state = DOWN_COMPLETE;
            }
            break;
        }

        case DOWN_COMPLETE:
        {
            current_down_state = DOWN_IDLE;
            down_cnt = 0;
            return 1;
            break;
        }

        default:
            current_down_state = DOWN_IDLE;
            break;
    }
    return 0;
}

#endif

// 200的台阶，可与ClimbStairs合并
// void UpStairs(void)
// {
//     //初始状态：前后均抬升一点（？）
//     //第一步，气缸伸长，前侧抬升
//     //第二步，底盘往前走，前侧放在台阶上，后侧放在地面上 upstairs_front_up upstairs_back_down
//     // LeftBack:599219
//     // RightBack:-565085
//     // LeftFront:-5087
//     // RightFront:-12602
//     //第三步，收气缸
//     //第四步，后侧2006推动
//     //第五步，收回
//     // 假设按下 rc_engineer_data.button10_is_climb_trigger 是触发一键攀爬的按钮
//     if ( current_climb_state == CLIMB_IDLE)
//     {
//         // 触发一键攀爬，开始第一步
//         //Extend_Cylinder(); // 在开始之前先伸长气缸 (对应原图步骤2)
//         if (climb_cnt == 1)
//         current_climb_state = CLIMB_STEP1_FRONT_UP;
//     }
//
//     switch (current_climb_state)
//     {
//         case CLIMB_IDLE:
//         {
//             // 保持空闲，等待触发
//              Change_dji_loc(DJI_M_CLIMB_LF,-climb_front_up);
//              Change_dji_loc(DJI_M_CLIMB_RF,climb_front_up);
//             Change_dji_loc(DJI_M_CLIMB_RB,100000);
//             Change_dji_loc(DJI_M_CLIMB_LB,-100000);
//             break;
//         }
//
//         // --- 步骤 1：前侧抬升，气缸抬升 ---
//         case CLIMB_STEP1_FRONT_UP:
//         {
//             // 前轮抬到200平齐，后轮触地 (原图步骤2 + 原按钮)
//             Change_dji_loc(DJI_M_CLIMB_LF,-climb_front_up);
//             Change_dji_loc(DJI_M_CLIMB_RF,climb_front_up);
//             Change_dji_loc(DJI_M_CLIMB_RB,0);
//             Change_dji_loc(DJI_M_CLIMB_LB,0);
//             HAL_GPIO_WritePin(CYLINDER_GPIO_PORT,CYLINDER_PIN1,GPIO_PIN_SET);
//             HAL_GPIO_WritePin(CYLINDER_GPIO_PORT,CYLINDER_PIN2,GPIO_PIN_SET);
//             // 判断电机是否到达目标位置 (或等待气缸伸长)
//             // 假设我们使用一个简单的延时来等待气缸伸长完成
//             // if (is_motor_cplt(DJI_M_CLIMB_LF,-front_up)&&is_motor_cplt(DJI_M_CLIMB_RF,front_up))
//             if (is_motor_cplt(DJI_M_CLIMB_LF,-climb_front_up)&&is_motor_cplt(DJI_M_CLIMB_RF,climb_front_up))//&&climb_cnt == 2)
//             {
//                 current_climb_state = CLIMB_STEP2_BASE_FORWARD;
//             }
//             break;
//         }
//
//         // --- 步骤 2：底盘向前移动 ---
//         case CLIMB_STEP2_BASE_FORWARD:
//         {
//             // 底盘向前移动，前轮搭在台子上 (原图步骤3)
//             cha_remote(0,1000,0);
//             if (fabsf(lcResult.y-ForestEdge)<10 || climb_cnt == 2)
//             {
//                 // 停止向前移动
//                 cha_remote(0,0,0);
//
//                 current_climb_state = CLIMB_STEP3_LIFT_UP;
//             }
//             break;
//         }
//
//         // --- 步骤 3：3508抬升车身 ---
//         case CLIMB_STEP3_LIFT_UP:
//         {
//             // 四个3508一起抬升底盘，将车身向上抬 (原按钮)
//             // 此处抬升需要一个时间来完成，因为是速度控制或目标位置很远
//             Change_dji_loc(DJI_M_CLIMB_LF,-front_up2);
//             Change_dji_loc(DJI_M_CLIMB_RF,front_up2);
//             Change_dji_loc(DJI_M_CLIMB_LB,back_up);
//             Change_dji_loc(DJI_M_CLIMB_RB,-back_up);
//             // HAL_GPIO_WritePin(CYLINDER_GPIO_PORT,CYLINDER_PIN1,GPIO_PIN_RESET);
//             // HAL_GPIO_WritePin(CYLINDER_GPIO_PORT,CYLINDER_PIN2,GPIO_PIN_RESET);
//
//             if (is_motor_cplt(DJI_M_CLIMB_LF,-front_up2)&&is_motor_cplt(DJI_M_CLIMB_RF,front_up2)
//                 &&is_motor_cplt(DJI_M_CLIMB_LB,back_up)&&is_motor_cplt(DJI_M_CLIMB_RB,-back_up))//&&climb_cnt == 4)
//             {
//                 current_climb_state = CLIMB_STEP4_REAR_FORWARD;
//             }
//             break;
//         }
//
//         // --- 步骤 4：后侧2006推动 ---
//         case CLIMB_STEP4_REAR_FORWARD:
//         {
//             // 2006推动底盘向前运动，让后轮也上台阶 (原图步骤6 + 原按钮)
//             Change_dji_speed(DJI_2006_L, -8000);
//             Change_dji_speed(DJI_2006_R, 8000);
//
//             if (fabsf(lcResult.y+800-ForestEdge)<10 || climb_cnt == 3)
//             {
//                  // 停止向前移动
//                 Change_dji_speed(DJI_2006_L, 0);
//                 Change_dji_speed(DJI_2006_R, 0);
//
//                 current_climb_state = CLIMB_STEP5_RESET_ALL;
//             }
//             break;
//         }
//
//         // --- 步骤 6：电机归位 ---
//         case CLIMB_STEP5_RESET_ALL:
//         {
//             // 四个3508归位 (原图步骤7 + 原按钮)
//             Change_dji_loc(DJI_M_CLIMB_LF,-300000);
//             Change_dji_loc(DJI_M_CLIMB_RF,300000);
//             Change_dji_loc(DJI_M_CLIMB_LB,-100000);
//             Change_dji_loc(DJI_M_CLIMB_RB,100000);
//
//             // 假设归位需要 TARGET_HOME_LOC 运行时间
//             if (is_motor_cplt(DJI_M_CLIMB_LF,-300000)&&is_motor_cplt(DJI_M_CLIMB_RF,300000)
//                 &&is_motor_cplt(DJI_M_CLIMB_LB,-100000)&&is_motor_cplt(DJI_M_CLIMB_RB,100000))
//             {
//                 current_climb_state = CLIMB_COMPLETE;
//             }
//             break;
//         }
//
//         case CLIMB_COMPLETE:
//         {
//             current_climb_state = CLIMB_IDLE;
//             climb_cnt = 0;
//             break;
//         }
//
//         default:
//             current_climb_state = CLIMB_IDLE;
//             break;
//     }
// }

//580
//320 (320 580)  (-1480,1180)-> (-1180,1480)
