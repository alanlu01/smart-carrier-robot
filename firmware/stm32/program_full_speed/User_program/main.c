#include "main.h"
#include "ultrasonic.h"
#include <stdio.h>
#include <string.h> // sscanf 與 strncmp 會用到

// ==========================================
// 資料結構定義
// ==========================================
typedef struct {
    float Kp;
    float Ki;
    float integral;
    float integral_max;
    float output_max;
		int stall_counter; // 新增：失速計數器
} PI_Controller;

PI_Controller PI_A, PI_B, PI_C, PI_D;

typedef struct {
    double RT; 
    float TG;  
    short PWM; 
} MOTOR_T;

MOTOR_T Motor_A, Motor_B, Motor_C, Motor_D;

// 全域變數
float dist[5] = {0}; // 存 4 個距離 (index 0 不用)
#define SAFE_DISTANCE 30.0f 

// ==========================================
// 共用型 PI 控制函式
// ==========================================
short SPEED_PidCtl(PI_Controller *pi, float target, float current)
{
    float error = target - current;
    
    // --- 新增：失速/斷線保護機制 ---
    // 如果目標速度不為 0，但實際讀數接近 0 (小於 10 代表幾乎沒動)
    if (target != 0.0f && current > -10.0f && current < 10.0f) {
        pi->stall_counter++;
        if (pi->stall_counter > 50) { // 連續約 500ms 沒反應
            pi->integral = 0;         // 清除積分，防止暴走
            return 0;                 // 強制輸出 0，保護馬達
        }
    } else {
        pi->stall_counter = 0;        // 運作正常，計數器歸零
    }
    
    // 目標為 0 時，順便把積分清零，煞車會更乾脆，減少慣性滑行
    if (target == 0.0f) {
        pi->integral = 0;
    }
    pi->integral += error;
		
    if(pi->integral > pi->integral_max) pi->integral = pi->integral_max;
    else if(pi->integral < -pi->integral_max) pi->integral = -pi->integral_max;
		
		// 新增：前饋控制 (Feed-Forward) ??
    // 將目標脈衝直接乘上物理轉換比例 (7200 / 42240) = 0.1704
    float feed_forward = target * 0.1704f;
    
    float output = feed_forward + (pi->Kp * error) + (pi->Ki * pi->integral);
    
    if(output > pi->output_max) output = pi->output_max;
    else if(output < -pi->output_max) output = -pi->output_max;
    
    return (short)output;
}

// ==========================================
//避障程式迷宮自走車
// ==========================================
#define DIST_FRONT_SAFE   45   // 前方安全距離
#define DIST_SIDE_SAFE    25   // 側邊防撞距離
#define DIST_TURN_CHECK   35   // 判斷左右是否可轉
#define DIST_BACK_SAFE    30   // 後退安全距離

#define STRAFE_LIMIT      30   // 遇到長牆的極限 (1.5秒 = 30 * 50ms)
#define SPEED_MAX         20000 // 馬達最大目標轉速

void AI_ziyou_bizhang(void)
{
    static u32 systick_ms_bak = 0;
    static int bz_num = 0, bz_num_bak = 0;
    static int strafe_timer = 0;   // 避免遇到長牆的耐性計時器
    static int extend_timer = 0;   // 為了徹底閃開障礙物的「延續計時器」
    
    int dist_L, dist_B, dist_F, dist_R;

    if (millis() - systick_ms_bak > 50)
    {
        systick_ms_bak = millis();

        dist_L = dist[1]; dist_B = dist[2]; dist_F = dist[3]; dist_R = dist[4];

   
        if (dist_F >= DIST_FRONT_SAFE) 
        {
            if (extend_timer > 0 && dist_L > DIST_SIDE_SAFE && dist_R > DIST_SIDE_SAFE) 
            {
                extend_timer--; 
                // 讓 bz_num 保持在 4 或 5，車子會繼續平移把身位徹底讓開
            }
            else 
            {
                extend_timer = 0; // 點數扣完，或是有撞牆危險，中斷延續
                
                // 真正安全了，檢查側邊微調或全速直走
                if (dist_R < DIST_SIDE_SAFE) bz_num = 6;      // 右邊太近 → 向左前斜行閃避
                else if (dist_L < DIST_SIDE_SAFE) bz_num = 7; // 左邊太近 → 向右前斜行閃避
                else bz_num = 3;                              // 全面安全 → 全速直走
            }
        }
        else 
        {
            // 前方有障礙物
            if (dist_L > DIST_TURN_CHECK && dist_L >= dist_R) 
            {
                bz_num = 4; // 向左平移
                extend_timer = 10; // 充值 500毫秒的延續時間 (10 * 50ms)
            }
            else if (dist_R > DIST_TURN_CHECK && dist_R > dist_L) 
            {
                bz_num = 5; // 向右平移
                extend_timer = 10; // 充值 500毫秒的延續時間 (10 * 50ms)
            }
            else 
            {
                // 死胡同判斷
                bz_num = (dist_B > DIST_BACK_SAFE) ? 1 : 0; // 倒車 或 停止
                extend_timer = 0; // 死胡同不需要延續
            }
        }

        // ==========================================
        // 2. 避免長牆的耐性計時器
        // ==========================================
        if (bz_num == 4 || bz_num == 5) 
        {
            strafe_timer++;
            if (strafe_timer > STRAFE_LIMIT) 
            {
                // 超過 1.5 秒，強制將狀態改為原地轉彎
                bz_num = (bz_num == 4) ? 8 : 9; 
            }
        }
        else 
        {
            strafe_timer = 0; // 只要不是平移狀態，計數器就歸零
        }
                
        // ==========================================
        // 執行馬達動作
        // ==========================================

			if (bz_num != bz_num_bak)
        {
            switch (bz_num)
            {
                case 0: Motor_A.TG = 0; Motor_B.TG = 0; Motor_C.TG = 0; Motor_D.TG = 0; break;
                case 1: Motor_A.TG = -SPEED_MAX; Motor_B.TG = SPEED_MAX; Motor_C.TG = -SPEED_MAX; Motor_D.TG = SPEED_MAX; break;
                case 3: Motor_A.TG = SPEED_MAX; Motor_B.TG = -SPEED_MAX; Motor_C.TG = SPEED_MAX; Motor_D.TG = -SPEED_MAX; break;
                
                // 這裡絕對不可以有 Delay_ms！
                case 4: Motor_A.TG = -SPEED_MAX; Motor_B.TG = -SPEED_MAX; Motor_C.TG = SPEED_MAX; Motor_D.TG = SPEED_MAX; break;
                case 5: Motor_A.TG = SPEED_MAX; Motor_B.TG = SPEED_MAX; Motor_C.TG = -SPEED_MAX; Motor_D.TG = -SPEED_MAX; break;
                
                case 6: Motor_A.TG = 0; Motor_B.TG = -SPEED_MAX; Motor_C.TG = SPEED_MAX; Motor_D.TG = 0; break;
                case 7: Motor_A.TG = SPEED_MAX; Motor_B.TG = 0; Motor_C.TG = 0; Motor_D.TG = -SPEED_MAX; break;
                case 8: Motor_A.TG = -SPEED_MAX; Motor_B.TG = -SPEED_MAX; Motor_C.TG = -SPEED_MAX; Motor_D.TG = -SPEED_MAX; break;
                case 9: Motor_A.TG = SPEED_MAX; Motor_B.TG = SPEED_MAX; Motor_C.TG = SPEED_MAX; Motor_D.TG = SPEED_MAX; break;
            }
            bz_num_bak = bz_num;
			}
    }
}

// --- ROS2 通訊與運動學變數 ---
#define RX_BUF_SIZE 64
char rx_buffer[RX_BUF_SIZE];
uint8_t rx_index = 0;
uint8_t cmd_received_flag = 0; // 收到完整指令的旗標

#define K_PARAM      0.207f    // 麥克納姆輪幾何參數 (L + W)
#define VEL_TO_TG    15761.0f  // m/s 轉 TG 的比例係數

// ROS 指令轉換至既有內部速度尺度(0.48倍)
#define ROS_CMD_VX_GAIN  2.08f
#define ROS_CMD_VY_GAIN  2.08f
#define ROS_CMD_W_GAIN   2.08f

float target_vx = 0.0f; // 最終目標前後線速度
float target_vy = 0.0f; // 最終目標左右平移速度
float target_w  = 0.0f; // 最終目標旋轉角速度

// 紀錄系統目前的「平滑過渡速度」
float current_vx = 0.0f;
float current_vy = 0.0f;
float current_w  = 0.0f;

// 斜率限制步進值 (每 10ms 迴圈允許的最大變化量)
// 假設最高速度指令是 1.0，每次加 0.02 代表需要 0.5 秒 (50次迴圈) 才能從 0 加速到 1.0
// 可以依據實際打滑狀況，把這些數值調大 (加速變快) 或調小 (加速變緩)
#define MAX_ACCEL_V 0.01f  // 線速度平滑步進值 (前後、平移)
#define MAX_ACCEL_W 0.03f  // 角速度平滑步進值 (旋轉)

uint32_t ros_timeout_counter = 0; // 通訊看門狗計數器

// 運動學解算函式
void ROS_Set_Velocity(float vx, float vy, float w) {
    float v_a, v_b, v_c, v_d;

    // 1. 運動學矩陣解算
    v_a = vx - vy - (w * K_PARAM);
    v_b = vx + vy + (w * K_PARAM);
    v_c = vx + vy - (w * K_PARAM);
    v_d = vx - vy + (w * K_PARAM);

    // 2. 啟動單輪機械誤差校正係數
    // 針對「前行輕微偏左」，我們把左邊加強 2%，右邊削弱 2%
    float ratio_A = 1.005f;  // 左前輪
    float ratio_B = 1.0f;  // 右前輪
    float ratio_C = 0.998f;  // 左後輪
    float ratio_D = 0.994f;  // 右後輪

    // 3. 轉換為 TG 並套用馬達反向(B,D取負)，這次記得乘上 ratio！
    Motor_A.TG = (v_a * VEL_TO_TG * ratio_A);
    Motor_B.TG = (-v_b * VEL_TO_TG * ratio_B);
    Motor_C.TG = (v_c * VEL_TO_TG * ratio_C);
    Motor_D.TG = (-v_d * VEL_TO_TG * ratio_D);

    // 4. 安全限幅，使用原本定義好的 SPEED_MAX 避免型態衝突
    /*if(Motor_A.TG > SPEED_MAX) Motor_A.TG = SPEED_MAX;
    else if(Motor_A.TG < -SPEED_MAX) Motor_A.TG = -SPEED_MAX;
    
    if(Motor_B.TG > SPEED_MAX) Motor_B.TG = SPEED_MAX;
    else if(Motor_B.TG < -SPEED_MAX) Motor_B.TG = -SPEED_MAX;
    
    if(Motor_C.TG > SPEED_MAX) Motor_C.TG = SPEED_MAX;
    else if(Motor_C.TG < -SPEED_MAX) Motor_C.TG = -SPEED_MAX;
    
    if(Motor_D.TG > SPEED_MAX) Motor_D.TG = SPEED_MAX;
    else if(Motor_D.TG < -SPEED_MAX) Motor_D.TG = -SPEED_MAX;*/
}

// 解析 ROS2 指令
void Parse_ROS2_Command(void) {
    if (cmd_received_flag) {
        if (strncmp(rx_buffer, "$CMD,", 5) == 0) {
            if (sscanf(rx_buffer, "$CMD,%f,%f,%f", &target_vx, &target_vy, &target_w) == 3)
            {
                target_vx *= ROS_CMD_VX_GAIN;
								target_vy *= ROS_CMD_VY_GAIN;
								target_w  *= ROS_CMD_W_GAIN;
            }
            ros_timeout_counter = 0; //收到合法指令,計數器歸零
        }
    }
    cmd_received_flag = 0;
}

// ==========================================
// 主程式
// ==========================================
int main(void)
{
    uint32_t timer_tick = 0; 

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SysTickConfig();
    UART1_Init(115200);
    
    MOTOR_AB_Init();
    Delay_ms(5);
    MOTOR_CD_Init();
    Delay_ms(5);
    ENCODER_A_Init();
    ENCODER_B_Init();
    ENCODER_C_Init();
    ENCODER_D_Init();
             
    HCSR04_Init();
    
    PI_A = (PI_Controller){0.05f, 0.01f, 0.0f, 400000.0f, 7200.0f, 0}; 
		PI_B = (PI_Controller){0.05f, 0.01f, 0.0f, 400000.0f, 7200.0f, 0};
		PI_C = (PI_Controller){0.05f, 0.01f, 0.0f, 400000.0f, 7200.0f, 0};
		PI_D = (PI_Controller){0.05f, 0.01f, 0.0f, 400000.0f, 7200.0f, 0};
		
		Motor_A.PWM = 0;
		Motor_B.PWM = 0;
		Motor_C.PWM = 0;
		Motor_D.PWM = 0;
    
    Motor_A.TG = 0;//SPEED_MAX;//左前
    Motor_B.TG = 0;//-SPEED_MAX;//右前
    Motor_C.TG = 0;//SPEED_MAX;//左後
    Motor_D.TG = 0;//-SPEED_MAX;//右後
    
    printf("\r\n--- 4WD Robot Run (Blocking Obstacle Avoidance) ---\r\n");

    while (1)
    {
				
				// 處理 ROS2 傳來的指令
        Parse_ROS2_Command();
			
				// ROS2 通訊安全看門狗(Watchdog)
        ros_timeout_counter++;
        if (ros_timeout_counter > 500) {
            // 觸發看門狗時，不再瞬間煞停，而是將目標值歸零，讓斜率控制器平滑煞車
            target_vx = 0.0f;
            target_vy = 0.0f;
            target_w  = 0.0f;
            ros_timeout_counter = 500;
        }
			
        // 1. 超音波感測器排程
        if (timer_tick % 240 == 0)        HCSR04_Trigger(1);
        else if (timer_tick % 240 == 60)  HCSR04_Trigger(2);
        else if (timer_tick % 240 == 120) HCSR04_Trigger(3);
        else if (timer_tick % 240 == 180) HCSR04_Trigger(4); 

        dist[1] = HCSR04_Read(1);
        dist[2] = HCSR04_Read(2);
        dist[3] = HCSR04_Read(3);
        dist[4] = HCSR04_Read(4);

        // 2. 呼叫避障邏輯 (注意：如果觸發，這裡會卡住 1.3 秒)
        //AI_ziyou_bizhang();
        
        // 3. PID 控制與馬達更新 (每 10 次迴圈，約 10ms 執行一次)
        if (timer_tick % 10 == 0) {
            /*Motor_A.RT = (float)((int16_t)ENCODER_A_GetCounter() * 600);
            ENCODER_A_SetCounter(0);
            Motor_B.RT = (float)((int16_t)ENCODER_B_GetCounter() * 600);
            ENCODER_B_SetCounter(0);
            Motor_C.RT = (float)((int16_t)ENCODER_C_GetCounter() * 600);
            ENCODER_C_SetCounter(0);
            Motor_D.RT = (float)((int16_t)ENCODER_D_GetCounter() * 600);
            ENCODER_D_SetCounter(0);*/
					
						// ==========================================
            // 速度斜率限制器 (Velocity Ramp)
            // ==========================================
            // 平滑逼近目標 X 線速度
            if (current_vx < target_vx - MAX_ACCEL_V) current_vx += MAX_ACCEL_V;
            else if (current_vx > target_vx + MAX_ACCEL_V) current_vx -= MAX_ACCEL_V;
            else current_vx = target_vx;

            // 平滑逼近目標 Y 線速度
            if (current_vy < target_vy - MAX_ACCEL_V) current_vy += MAX_ACCEL_V;
            else if (current_vy > target_vy + MAX_ACCEL_V) current_vy -= MAX_ACCEL_V;
            else current_vy = target_vy;

            // 平滑逼近目標 Z 角速度
            if (current_w < target_w - MAX_ACCEL_W) current_w += MAX_ACCEL_W;
            else if (current_w > target_w + MAX_ACCEL_W) current_w -= MAX_ACCEL_W;
            else current_w = target_w;

            // 將經過平滑處理的速度送入運動學解算，產生平穩變化的馬達 TG 目標
            ROS_Set_Velocity(current_vx, current_vy, current_w);
            // ==========================================
					
						// 讀取原始數值
            float raw_A = (float)((int16_t)ENCODER_A_GetCounter() * 600);
            float raw_B = (float)((int16_t)ENCODER_B_GetCounter() * 600);
            float raw_C = (float)((int16_t)ENCODER_C_GetCounter() * 600);
            float raw_D = (float)((int16_t)ENCODER_D_GetCounter() * 600);
            
            // 清零計數器
            ENCODER_A_SetCounter(0);
            ENCODER_B_SetCounter(0);
            ENCODER_C_SetCounter(0);
            ENCODER_D_SetCounter(0);

            // 新增：EMA 低通濾波，徹底消除乘 600 帶來的頓挫階梯感！
            Motor_A.RT = (0.85f * Motor_A.RT) + (0.15f * raw_A);
            Motor_B.RT = (0.85f * Motor_B.RT) + (0.15f * raw_B);
            Motor_C.RT = (0.85f * Motor_C.RT) + (0.15f * raw_C);
            Motor_D.RT = (0.85f * Motor_D.RT) + (0.15f * raw_D);
            
            Motor_A.PWM = SPEED_PidCtl(&PI_A, Motor_A.TG, Motor_A.RT);
            Motor_B.PWM = SPEED_PidCtl(&PI_B, Motor_B.TG, Motor_B.RT);
            Motor_C.PWM = SPEED_PidCtl(&PI_C, Motor_C.TG, Motor_C.RT);
            Motor_D.PWM = SPEED_PidCtl(&PI_D, Motor_D.TG, Motor_D.RT);
            
            MOTOR_A_SetSpeed(Motor_A.PWM);
            MOTOR_B_SetSpeed(Motor_B.PWM);
            MOTOR_C_SetSpeed(Motor_C.PWM);
            MOTOR_D_SetSpeed(Motor_D.PWM);
        }
				
				// 新增：4. 每 500ms 印一次資料，方便監控且不會卡死 PID
				if (timer_tick % 500 == 0) {
						printf("A_PWM: %d, A_RT: %f\r\n", Motor_A.PWM, Motor_A.RT);
						printf("B_PWM: %d, B_RT: %f\r\n", Motor_B.PWM, Motor_B.RT);
						printf("C_PWM: %d, C_RT: %f\r\n", Motor_C.PWM, Motor_C.RT);
						printf("D_PWM: %d, D_RT: %f\r\n", Motor_D.PWM, Motor_D.RT);
				}

        Delay_ms(1); 
				timer_tick++;
    }
}
