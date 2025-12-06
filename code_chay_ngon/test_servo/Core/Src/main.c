/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "math.h"
#include "stdbool.h"
#include "mpu6050.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

typedef enum {
    STATE_IDLE,
    STATE_FORWARD,
    STATE_BACKWARD,
    STATE_LEFT,
    STATE_RIGHT,
		STATE_STAND,
		STATE_SIT
} RobotState;

volatile RobotState robot_state = STATE_IDLE;
volatile uint8_t new_command = 0;
uint8_t data_rx1;

/*
	**********************MPU Sensor*********************
*/



/*
	**********************MPU Sensor*********************
*/

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*
***************************	DEFINE SERVO ******************************
*/
#define SERVO_ARR 					3029
#define SERVO_MIN_ANGLE 		0
#define SERVO_MAX_ANGLE 		180
#define PULSE_MIN 					0.5f
#define PULSE_MAX 					2.5f
#define NUM_SERVOS          12

/*
***************************	DEFINE SERVO ******************************
*/

/*
*************************** DEFINE KINEMATICS ***************************
*/
#define PI 3.141592653589793f
#define RAD2DEG(x) ((x) * 180.0f / PI)
#define DEG2RAD(x) ((x) * PI / 180.0f)
#define GAIT_STEP_LENGTH    0.06f
#define GAIT_STEP_HEIGHT    0.04f
#define GAIT_CYCLE_TIME     1000
#define GAIT_DUTY_FACTOR    0.70f
#define GAIT_TIME_STEP      50

#define STAND_X_LEFT     0.00f
#define STAND_Y_LEFT     0.05f
#define STAND_Z_LEFT    -0.18f

#define STAND_X_RIGHT    0.00f
#define STAND_Y_RIGHT   -0.05f
#define STAND_Z_RIGHT   -0.18f

/*
*************************** DEFINE KINEMATICS ***************************
*/

/*
*************************** ROBOT's LENGTH *************************** 
*/
float link1 = 0.03f;
float link2 = 0.115f;
float link3 = 0.135f;
float phi = DEG2RAD(90.0f);

/*
*************************** ROBOT's LENGTH *************************** 
*/

/*
*************************** Variable Control ***************************
*/
int current_angles[NUM_SERVOS] = {90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90};
int target_angles[NUM_SERVOS] = {90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90};
int current_angles_for_calib[NUM_SERVOS] = {90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90};
int target_angles_for_calib[NUM_SERVOS] = {90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90};

int stand[NUM_SERVOS] = {6,2,-40, -6,-2,-40, 6,2,-40,-6,-2,-40};
int sit[NUM_SERVOS] = {6,2,-75, -6,-2,-75, 6,2,-75,-6,-2,-5};
int python_homing[NUM_SERVOS] = {0,47,-49,0,-47,-49,0,47,-49,0,47,-49};
int servo_init[NUM_SERVOS] = {90,90,40,97,75,140,90,74,47,87,106,108};
int angle_[NUM_SERVOS] = {90,90,90,97,76,90,90,74,97,87,106,60};

const int direction[NUM_SERVOS] = {1, +1, +1, 1, +1, -1, -1, +1, 1, 1, -1, 1};

/*
*************************** Variable Control ***************************
*/

/*
*************************** Variable kinematics ***************************
*/
float theta_real[3];
float x_left = 0.0f, y_left = 0.05f, z_left = -0.18f;
float x_right = 0.0f, y_right = -0.05f, z_right = -0.18f;
bool state_left = false;
bool state_right = true;
uint32_t gait_time_ms = 0;
bool is_walking = false;

static const float leg_origins[4][3] = {
    { 0.25205f/2.0f,  0.105577f/2.0f, 0.0f},
    { 0.25205f/2.0f, -0.105577f/2.0f, 0.0f},
    {-0.25205f/2.0f,  0.105577f/2.0f, 0.0f},
    {-0.25205f/2.0f, -0.105577f/2.0f, 0.0f}
};

/*
*************************** Variable kinematics ***************************
*/

/*
*************************** FUNCTION CONTROL SERVO ***************************
*/
void Servo_SetAngle1(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f);   
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty);	
}

void Servo_SetAngle2(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty);	
}

void Servo_SetAngle3(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f);    
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, duty);
}

void Servo_SetAngle4(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f);  
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, duty);	
}

void Servo_SetAngle5(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f);    
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, duty);
}

void Servo_SetAngle6(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f);   
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, duty);
}

void Servo_SetAngle7(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f); 
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, duty);
}

void Servo_SetAngle8(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, duty);
}

void Servo_SetAngle9(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f);   
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, duty);
}

void Servo_SetAngle10(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, duty);
}

void Servo_SetAngle11(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, duty);
}
   
void Servo_SetAngle12(int angle) {
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    float pulse_ms = PULSE_MIN + ((float)angle / SERVO_MAX_ANGLE) * (PULSE_MAX - PULSE_MIN);
    uint16_t duty = (uint16_t)(pulse_ms * 1000.0f);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, duty);
}

void Servo_SetAngle(int servo_id, int angle) {
    switch (servo_id) {
        case 0: Servo_SetAngle1(angle); break;
        case 1: Servo_SetAngle2(angle); break;
        case 2: Servo_SetAngle3(angle); break;
        case 3: Servo_SetAngle4(angle); break;
        case 4: Servo_SetAngle5(angle); break;
        case 5: Servo_SetAngle6(angle); break;
        case 6: Servo_SetAngle7(angle); break;
        case 7: Servo_SetAngle8(angle); break;
        case 8: Servo_SetAngle9(angle); break;
        case 9: Servo_SetAngle10(angle); break;
        case 10: Servo_SetAngle11(angle); break;
        case 11: Servo_SetAngle12(angle); break;
    }
}

void Set_Target_Angles(int angles[NUM_SERVOS]) {
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (angles[i] > SERVO_MAX_ANGLE) {
            target_angles[i] = SERVO_MAX_ANGLE;
        } else {
            target_angles[i] = angles[i];
        }
    }
}

int Update_All_Servos(void) {
    int all_done = 1;
    
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (current_angles[i] != target_angles[i]) {
            all_done = 0;
            
            if (current_angles[i] < target_angles[i]) {
                current_angles[i]++;
            } else {
                current_angles[i]--;
            }
            
            Servo_SetAngle(i, current_angles[i]);
        }
    }
    
    return all_done;
}

/*
*************************** FUNCTION CONTROL SERVO ***************************
*/

/*
*************************** FUNCTION CALIB SERVO FROM PYTHON ***************************
*/
void python_to_stm(int deg_calib[12], int goc_quay[12]) {
	for(int i=0; i<12; i++){
		goc_quay[i] = angle_[i] + direction[i] * (deg_calib[i] - python_homing[i]);
	}
}

int logan_angle[12];

void Smooth_Move_All(int angles[NUM_SERVOS]) {
    python_to_stm(angles, logan_angle);
    Set_Target_Angles(logan_angle);
    while (!Update_All_Servos()) {
        HAL_Delay(25);  
    }
}

void calib_servo(int *angle_calib){
	Servo_SetAngle1(angle_calib[0]);
	Servo_SetAngle2(angle_calib[1]);
	Servo_SetAngle3(angle_calib[2]);
	Servo_SetAngle4(angle_calib[3]);
	Servo_SetAngle5(angle_calib[4]);
	Servo_SetAngle6(angle_calib[5]);
	Servo_SetAngle7(angle_calib[6]);
	Servo_SetAngle8(angle_calib[7]);
	Servo_SetAngle9(angle_calib[8]);
	Servo_SetAngle10(angle_calib[9]);
	Servo_SetAngle11(angle_calib[10]);
	Servo_SetAngle12(angle_calib[11]);
}

/*
*************************** FUNCTION CALIB SERVO ***************************
*/

/*
*************************** FUNCTION CALCULATE KINEMATICS ***************************
*/
float point_to_rad(float p1, float p2) {
    if (p1 > 0 && p2 >= 0) return atanf(p2 / p1);
    else if (p1 == 0 && p2 >= 0) return PI / 2;
    else if (p1 < 0 && p2 >= 0) return -fabsf(atanf(p2 / p1)) + PI;
    else if (p1 < 0 && p2 < 0) return atanf(p2 / p1) + PI;
    else if (p1 > 0 && p2 < 0) return -fabsf(atanf(p2 / p1)) + 2 * PI;
    else if (p1 == 0 && p2 < 0) return PI * 3 / 2;
    else return 0;
}

void leg_IK_calc(float x, float y, float z, bool is_right, float *theta)
{
    float lenA = sqrtf(y*y + z*z);
    float a1 = point_to_rad(y, z);
    float a2 = asinf(sinf(phi) * link1 / lenA);
    float a3 = PI - a2 - phi;

    float theta1;
    if (is_right)
        theta1 = a1 - a3;
    else {
        theta1 = a1 + a3;
        if (theta1 >= 2 * PI) theta1 -= 2 * PI;
    }

    float R;
    if (is_right)
        R = theta1 - phi - PI/2;
    else
        R = theta1 + phi - PI/2;

    float cR = cosf(-R), sR = sinf(-R);
    float y_ = y * cR - z * sR;
    float z_ = y * sR + z * cR;
    float x_ = x;

    float lenB = sqrtf(x_*x_ + z_*z_);
    if (lenB >= (link2 + link3))
        lenB = (link2 + link3) * 0.99999f;

    float b1 = point_to_rad(x_, z_);
    float b2 = acosf((link2*link2 + lenB*lenB - link3*link3) / (2 * link2 * lenB));
    float b3 = acosf((link2*link2 + link3*link3 - lenB*lenB) / (2 * link2 * link3));

    float theta2 = b1 - b2;
    float theta3 = PI - b3;

    theta2 -= 1.5f * PI;
    float t1, t2, t3;
    if (is_right) {
        t1 = theta1 - PI;
        t2 = theta2 + DEG2RAD(45);
    } else {
        if (theta1 > PI) t1 = theta1 - 2 * PI;
        else t1 = theta1;
        t2 = -theta2 - DEG2RAD(45);
    }
    t3 = -theta3 + DEG2RAD(45);

    theta[0] = RAD2DEG(t1);
    theta[1] = RAD2DEG(t2);
    theta[2] = RAD2DEG(t3);
}

/*
*************************** FUNCTION CALCULATE KINEMATICS ***************************
*/

/*
*************************** TROT GAIT ***************************
*/
typedef struct {
    float x;
    float y;
    float z;
} FootPos;

FootPos get_foot_position(int leg_id, float phase, 
                          float step_length, float step_height,
                          float duty_factor, float custom_base_y) 
{
    FootPos pos;
    
    float base_x = 0.0f;
    float base_z = -0.18f;
    
    float base_y;
    if (leg_id == 0 || leg_id == 2) {
        base_y = custom_base_y;   // Dùng giá trị tùy chỉnh
    } else {
        base_y = -custom_base_y;  // Âm cho chân phải
    }
    
    float leg_phase;
    if (leg_id == 0 || leg_id == 3) {
        leg_phase = phase;
    } else {
        leg_phase = phase + 0.5f;
        if (leg_phase >= 1.0f) leg_phase -= 1.0f;
    }
    
    if (leg_phase < duty_factor) {
        float stance_ratio = leg_phase / duty_factor;
        pos.x = base_x + step_length/2.0f - stance_ratio * step_length;
        pos.y = base_y;
        pos.z = base_z;
    } else {
        float swing_ratio = (leg_phase - duty_factor) / (1.0f - duty_factor);
        pos.x = base_x - step_length/2.0f + swing_ratio * step_length;
        pos.y = base_y;
        pos.z = base_z + step_height * 4.0f * swing_ratio * (1.0f - swing_ratio);
    }
    
    return pos;
}

FootPos get_foot_position1(int leg_id, float phase, 
                          float step_length, float step_height,
                          float duty_factor, float custom_base_y) 
{
    FootPos pos;
    
    float base_x = 0.0f;
    float base_z = -0.19f;
    
    float base_y;
    if (leg_id == 0 || leg_id == 2) {
        base_y = custom_base_y;   // Dùng giá trị tùy chỉnh
    } else {
        base_y = -custom_base_y;  // Âm cho chân phải
    }
    
    float leg_phase;
    if (leg_id == 0 || leg_id == 3) {
        leg_phase = phase;
    } else {
        leg_phase = phase + 0.5f;
        if (leg_phase >= 1.0f) leg_phase -= 1.0f;
    }
    
    if (leg_phase < duty_factor) {
        float stance_ratio = leg_phase / duty_factor;
        pos.x = base_x + step_length/2.0f - stance_ratio * step_length;
        pos.y = base_y;
        pos.z = base_z;
    } else {
        float swing_ratio = (leg_phase - duty_factor) / (1.0f - duty_factor);
        pos.x = base_x - step_length/2.0f + swing_ratio * step_length;
        pos.y = base_y;
        pos.z = base_z + step_height * 4.0f * swing_ratio * (1.0f - swing_ratio);
    }
    
    return pos;
}

void apply_push_leg_compensation(int deg[12], int push_leg_id) {
    int servo_base = push_leg_id * 3;
    int homing = python_homing[servo_base + 2];
    int offset = deg[servo_base + 2] - homing;
    deg[servo_base + 2] = homing - offset;
}

/*
*************************** TROT GAIT - FORWARD ***************************
*/
void trot_gait_walk_improved(int num_cycles) 
{
    const float step_length = 0.04f;
    const float step_height = 0.02f;
    const float duty_factor = 0.65f;
    const int steps_per_cycle = 50;
    const int delay_ms = 15;
    
    int total_steps = num_cycles * steps_per_cycle;
    
    for (int step = 0; step < total_steps; step++) {
        float phase = (float)(step % steps_per_cycle) / (float)steps_per_cycle;
        
        FootPos foot[4];
        for (int leg = 0; leg < 4; leg++) {
            foot[leg] = get_foot_position(leg, phase, step_length, 
                                          step_height, duty_factor, 0.03);
        }
				foot[2] = get_foot_position1(2, phase, step_length, 
                                          step_height, duty_factor, 0.03);
        
        float theta[4][3];
        leg_IK_calc(foot[0].x, foot[0].y, foot[0].z, false, theta[0]);
        leg_IK_calc(foot[1].x, foot[1].y, foot[1].z, true, theta[1]);
        leg_IK_calc(foot[2].x, foot[2].y, foot[2].z, false, theta[2]);
        leg_IK_calc(foot[3].x, foot[3].y, foot[3].z, true, theta[3]);
        
        int deg[12];
        deg[0] = (int)(theta[0][0] + 0.5f);
        deg[1] = (int)(theta[0][1] + 0.5f);
        deg[2] = (int)(theta[0][2] + 0.5f);
        deg[3] = (int)(theta[1][0] + 0.5f);
        deg[4] = (int)(theta[1][1] + 0.5f);
        deg[5] = (int)(theta[1][2] + 0.5f);
        deg[6] = (int)(theta[2][0] + 0.5f);
        deg[7] = (int)(theta[2][1] + 0.5f);
        deg[8] = (int)(theta[2][2] + 0.5f);
        deg[9] = (int)(theta[3][0] + 0.5f);
        deg[10] = (int)(theta[3][1] + 0.5f);
        deg[11] = (int)(theta[3][2] + 0.5f);
        
        apply_push_leg_compensation(deg, 3);
        
        python_to_stm(deg, logan_angle);
        for (int i = 0; i < NUM_SERVOS; i++) {
            target_angles[i] = logan_angle[i];
            current_angles[i] = logan_angle[i];
            Servo_SetAngle(i, logan_angle[i]);
        }
        
        HAL_Delay(delay_ms);
    }
}

/*
*************************** TROT GAIT - BACKWARD ***************************
*/
void trot_gait_back(int num_cycles) 
{
    const float step_length = 0.04f;
    const float step_height = 0.02f;
    const float duty_factor = 0.68f;
    const int steps_per_cycle = 50;
    const int delay_ms = 15;
    
    int total_steps = num_cycles * steps_per_cycle;
    
    for (int step = 0; step < total_steps; step++) {
        float phase = (float)(step % steps_per_cycle) / (float)steps_per_cycle;
        
        FootPos foot[4];
        for (int leg = 0; leg < 4; leg++) {
            float base_x = 0.0f;
            float base_z = -0.18f;
            float base_y = (leg == 0 || leg == 2) ? 0.03f : -0.03f;
            
            float leg_phase = (leg == 0 || leg == 3) ? phase : phase + 0.5f;
            if (leg_phase >= 1.0f) leg_phase -= 1.0f;
            
            if (leg_phase < duty_factor) {
                float stance_ratio = leg_phase / duty_factor;
                foot[leg].x = base_x - step_length/2.0f + stance_ratio * step_length;
                foot[leg].y = base_y;
                foot[leg].z = base_z;
            } else {
                float swing_ratio = (leg_phase - duty_factor) / (1.0f - duty_factor);
                foot[leg].x = base_x + step_length/2.0f - swing_ratio * step_length;
                foot[leg].y = base_y;
                foot[leg].z = base_z + step_height * 4.0f * swing_ratio * (1.0f - swing_ratio);
            }
        }
        
        float theta[4][3];
        leg_IK_calc(foot[0].x, foot[0].y, foot[0].z, false, theta[0]);
        leg_IK_calc(foot[1].x, foot[1].y, foot[1].z, true, theta[1]);
        leg_IK_calc(foot[2].x, foot[2].y, foot[2].z, false, theta[2]);
        leg_IK_calc(foot[3].x, foot[3].y, foot[3].z, true, theta[3]);
        
        int deg[12];
        deg[0] = (int)(theta[0][0] + 0.5f);
        deg[1] = (int)(theta[0][1] + 0.5f);
        deg[2] = (int)(theta[0][2] + 0.5f);
        deg[3] = (int)(theta[1][0] + 0.5f);
        deg[4] = (int)(theta[1][1] + 0.5f);
        deg[5] = (int)(theta[1][2] + 0.5f);
        deg[6] = (int)(theta[2][0] + 0.5f);
        deg[7] = (int)(theta[2][1] + 0.5f);
        deg[8] = (int)(theta[2][2] + 0.5f);
        deg[9] = (int)(theta[3][0] + 0.5f);
        deg[10] = (int)(theta[3][1] + 0.5f);
        deg[11] = (int)(theta[3][2] + 0.5f);
        
        python_to_stm(deg, logan_angle);
        for (int i = 0; i < NUM_SERVOS; i++) {
            target_angles[i] = logan_angle[i];
            current_angles[i] = logan_angle[i];
            Servo_SetAngle(i, logan_angle[i]);
        }
        
        HAL_Delay(delay_ms);
    }
}

/*
*************************** TROT GAIT - TURN LEFT ***************************
*/
void trot_gait_turn_left(int num_cycles) 
{
    const float step_length = 0.042f;
    const float step_height = 0.022f;
    const float duty_factor = 0.68f;
    const int steps_per_cycle = 50;
    const int delay_ms = 15;
    
    int total_steps = num_cycles * steps_per_cycle;
    
    for (int step = 0; step < total_steps; step++) {
        float phase = (float)(step % steps_per_cycle) / (float)steps_per_cycle;
        
        FootPos foot[4];
        for (int leg = 0; leg < 4; leg++) {
            float base_x = 0.0f;
            float base_z = -0.18f;
            float base_y = (leg == 0 || leg == 2) ? 0.03f : -0.03f;
            
            float leg_phase = (leg == 0 || leg == 3) ? phase : phase + 0.5f;
            if (leg_phase >= 1.0f) leg_phase -= 1.0f;
            
            if (leg_phase < duty_factor) {
                float stance_ratio = leg_phase / duty_factor;
                foot[leg].x = base_x - step_length/2.0f + stance_ratio * step_length;
                foot[leg].y = base_y;
                foot[leg].z = base_z;
            } else {
                float swing_ratio = (leg_phase - duty_factor) / (1.0f - duty_factor);
                foot[leg].x = base_x + step_length/2.0f - swing_ratio * step_length;
                foot[leg].y = base_y;
                foot[leg].z = base_z + step_height * 4.0f * swing_ratio * (1.0f - swing_ratio);
            }
        }
        
        float theta[4][3];
        leg_IK_calc(foot[0].x, foot[0].y, foot[0].z, false, theta[0]);
        leg_IK_calc(foot[1].x, foot[1].y, foot[1].z, true, theta[1]);
        leg_IK_calc(foot[2].x, foot[2].y, foot[2].z, false, theta[2]);
        leg_IK_calc(foot[3].x, foot[3].y, foot[3].z, true, theta[3]);
        
        int deg[12];
        deg[0] = (int)(theta[0][0] + 0.5f);
        deg[1] = (int)(theta[0][1] + 0.5f);
        deg[2] = (int)(theta[0][2] + 0.5f);
        deg[3] = (int)(theta[1][0] + 0.5f);
        deg[4] = (int)(theta[1][1] + 0.5f);
        deg[5] = (int)(theta[1][2] + 0.5f);
        deg[6] = (int)(theta[2][0] + 0.5f);
        deg[7] = (int)(theta[2][1] + 0.5f);
        deg[8] = (int)(theta[2][2] + 0.5f);
        deg[9] = (int)(theta[3][0] + 0.5f);
        deg[10] = (int)(theta[3][1] + 0.5f);
        deg[11] = (int)(theta[3][2] + 0.5f);
        
        apply_push_leg_compensation(deg, 3);
        apply_push_leg_compensation(deg, 0);
        
        python_to_stm(deg, logan_angle);
        for (int i = 0; i < NUM_SERVOS; i++) {
            target_angles[i] = logan_angle[i];
            current_angles[i] = logan_angle[i];
            Servo_SetAngle(i, logan_angle[i]);
        }
        
        HAL_Delay(delay_ms);
    }
}

/*
*************************** TROT GAIT - TURN RIGHT ***************************
*/
void trot_gait_turn_right(int num_cycles) 
{
    const float step_length = 0.042f;
    const float step_height = 0.022f;
    const float duty_factor = 0.68f;
    const int steps_per_cycle = 50;
    const int delay_ms = 15;
    
    int total_steps = num_cycles * steps_per_cycle;
    
    for (int step = 0; step < total_steps; step++) {
        float phase = (float)(step % steps_per_cycle) / (float)steps_per_cycle;
        
        FootPos foot[4];
        for (int leg = 0; leg < 4; leg++) {
            foot[leg] = get_foot_position(leg, phase, step_length, 
                                          step_height, duty_factor, 0.038);
        }
        
        // Điều chỉnh z cho chân RF (leg 1)
        foot[1].z = -0.19f;  // RF thấp hơn
        
        float theta[4][3];
        leg_IK_calc(foot[0].x, foot[0].y, foot[0].z, false, theta[0]);
        leg_IK_calc(foot[1].x, foot[1].y, foot[1].z, true, theta[1]);
        leg_IK_calc(foot[2].x, foot[2].y, foot[2].z, false, theta[2]);
        leg_IK_calc(foot[3].x, foot[3].y, foot[3].z, true, theta[3]);
        
        int deg[12];
        deg[0] = (int)(theta[0][0] + 0.5f);
        deg[1] = (int)(theta[0][1] + 0.5f);
        deg[2] = (int)(theta[0][2] + 0.5f);
        deg[3] = (int)(theta[1][0] + 0.5f);
        deg[4] = (int)(theta[1][1] + 0.5f);
        deg[5] = (int)(theta[1][2] + 0.5f);
        deg[6] = (int)(theta[2][0] + 0.5f);
        deg[7] = (int)(theta[2][1] + 0.5f);
        deg[8] = (int)(theta[2][2] + 0.5f);
        deg[9] = (int)(theta[3][0] + 0.5f);
        deg[10] = (int)(theta[3][1] + 0.5f);
        deg[11] = (int)(theta[3][2] + 0.5f);
        
        apply_push_leg_compensation(deg, 2);
        apply_push_leg_compensation(deg, 3);
        
        python_to_stm(deg, logan_angle);
        for (int i = 0; i < NUM_SERVOS; i++) {
            target_angles[i] = logan_angle[i];
            current_angles[i] = logan_angle[i];
            Servo_SetAngle(i, logan_angle[i]);
        }
        
        HAL_Delay(delay_ms);
    }
}

/*
*************************** UART CALLBACK ***************************
*/
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
    if(huart->Instance == huart1.Instance){
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);  // Debug LED
        
        if(data_rx1 == 'F'){
            robot_state = STATE_FORWARD;
            new_command = 1;
        }
        else if(data_rx1 == 'B'){
            robot_state = STATE_BACKWARD;
            new_command = 1;
        }
        else if(data_rx1 == 'L'){
            robot_state = STATE_LEFT;
            new_command = 1;
        }
        else if(data_rx1 == 'R'){
            robot_state = STATE_RIGHT;
            new_command = 1;
        }
        else if(data_rx1 == 'U'){
            robot_state = STATE_STAND;
            new_command = 1;
        }
        else if(data_rx1 == 'D'){    
            robot_state = STATE_SIT;
            new_command = 1;
        }
        
        HAL_UART_Receive_IT(&huart1, &data_rx1, 1);
    }
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_I2C1_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
	HAL_UART_Receive_IT(&huart1, &data_rx1, 1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

  HAL_Delay(1000);
  calib_servo(servo_init);
  HAL_Delay(2000);
  Smooth_Move_All(stand);
  HAL_Delay(1500);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		
    if(new_command) {
        new_command = 0;  // Clear flag
        
        switch(robot_state) {
            case STATE_FORWARD:
                trot_gait_walk_improved(1);
                break;
                
            case STATE_BACKWARD:
                trot_gait_back(1);
                break;
                
            case STATE_LEFT:
                trot_gait_turn_left(1);
                break;
                
            case STATE_RIGHT:
                trot_gait_turn_right(1);
                break;
						
						case STATE_STAND:
                Smooth_Move_All(stand);
								HAL_Delay(500);
                break;
                
						case STATE_SIT:
                Smooth_Move_All(sit);
								HAL_Delay(500);
                break;
						
            case STATE_IDLE:
            default:
                // Không làm gì
                break;
        }
    }
    
    HAL_Delay(10);  // Tránh CPU chạy 100%

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 3029;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 3029;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 3029;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 71;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 4999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
