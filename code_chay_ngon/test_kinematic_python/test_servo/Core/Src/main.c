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
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*
***************************	DEFINE SERVO ******************************
*/

#define SERVO_ARR 					3029          // 330Hz
#define SERVO_MIN_ANGLE 		0
#define SERVO_MAX_ANGLE 		180
#define PULSE_MIN 					0.5f          // 0.5ms = 500μs
#define PULSE_MAX 					2.5f          // 2.5ms = 2500μs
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

int angle_for_calib[NUM_SERVOS] = {90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90};

int stand[NUM_SERVOS] = {0,4,-43, 0,-4,-43, 0,4,-43,0,-4,-43};

int home_stm[NUM_SERVOS] = {83, 90, 90, 99, 90, 85, 90, 80, 85, 90, 100, 85};

int python_homing[NUM_SERVOS] = {0,47,-49,0,-47,-49,0,47,-49,0,47,-49};

const int direction[NUM_SERVOS] = {-1, +1, +1, -1, +1, -1, -1, +1, +1, -1, -1, -1};
	
/*
*************************** Variable Control ***************************
*/
	
/*
*************************** Variable kinematics ***************************
*/
	
float theta_real[3];
	
float x_left = 0.0f, y_left = 0.03f, z_left = -0.18f;
float x_right = 0.0f, y_right = -0.03f, z_right = -0.18f;
	
bool state_left = false;
bool state_right = true;
	
static const float leg_origins[4][3] = {
    { 0.25205f/2.0f,  0.105577f/2.0f, 0.0f},   // LF
    { 0.25205f/2.0f, -0.105577f/2.0f, 0.0f},   // RF
    {-0.25205f/2.0f,  0.105577f/2.0f, 0.0f},   // LB
    {-0.25205f/2.0f, -0.105577f/2.0f, 0.0f}    // RB
};

/* NOTE: leg_origins index mapping chosen to match your servo ordering:
   IK_leg1 -> LF -> leg_origins[0]
   IK_leg2 -> RF -> leg_origins[1]
   IK_leg3 -> LB -> leg_origins[2]
   IK_leg4 -> RB -> leg_origins[3]
*/


	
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
*************************** FUNCTION CALIB SERVO FROM PYTHON AND SAY THANK TO CLAUDE (MY BRO) ***************************
*/

void python_to_stm(int deg_calib[12], int goc_quay[12]) {
	for(int i=0; i<12; i++){
		goc_quay[i] = home_stm[i] + direction[i] * (deg_calib[i] - python_homing[i]);
	}
}

int logan_angle[12];

void Smooth_Move_All(int angles[NUM_SERVOS]) {
		python_to_stm(angles, logan_angle);
    Set_Target_Angles(logan_angle);
    while (!Update_All_Servos()) {
        HAL_Delay(10);  
    }
}

/*
*************************** FUNCTION CALIB SERVO FROM PYTHON AND SAY THANK TO CLAUDE (MY BRO) ***************************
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
    // --- Joint 1 ---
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

    // --- Joint 2 & 3 ---
    float R;
    if (is_right)
        R = theta1 - phi - PI/2;
    else
        R = theta1 + phi - PI/2;

    // Quay hệ trục -R quanh trục X
    float cR = cosf(-R), sR = sinf(-R);
    // Tương đương với RotMatrix3D([-R,0,0]) * (x,y,z)
    float y_ = y * cR - z * sR;
    float z_ = y * sR + z * cR;
    float x_ = x; // quay quanh trục X nên x giữ nguyên

    float lenB = sqrtf(x_*x_ + z_*z_);
    if (lenB >= (link2 + link3))
        lenB = (link2 + link3) * 0.99999f;

    float b1 = point_to_rad(x_, z_);
    float b2 = acosf((link2*link2 + lenB*lenB - link3*link3) / (2 * link2 * lenB));
    float b3 = acosf((link2*link2 + link3*link3 - lenB*lenB) / (2 * link2 * link3));

    float theta2 = b1 - b2;
    float theta3 = PI - b3;

    // --- Angle correction ---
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

    // --- Output (deg) ---
    theta[0] = RAD2DEG(t1);
    theta[1] = RAD2DEG(t2);
    theta[2] = RAD2DEG(t3);
}

int deg[12] = {6,2,-40,-6,-2,-40, 6,2,-40,-6,-2,-40};

/*
*************************** TROT GAIT - 4 LEGS ***************************
*/

// Cấu trúc lưu tọa độ 1 chân
typedef struct {
    float x;
    float y;
    float z;
} FootPos;

FootPos get_foot_position(int leg_id, float phase, 
                          float step_length, float step_height,
                          float duty_factor) 
{
    FootPos pos;

    float base_x = 0.0f;
    float base_z = -0.18f;

    float base_y;
    if (leg_id == 0 || leg_id == 2) {  
        base_y = 0.03f;
    } else {  
        base_y = -0.03f;
    }
    
    float leg_phase;
    if (leg_id == 0 || leg_id == 3) {  
        leg_phase = phase;
    } else {  
        leg_phase = phase + 0.5f;
        if (leg_phase >= 1.0f) leg_phase -= 1.0f;
    }
    
    // Tính STANCE hoặc SWING
    if (leg_phase < duty_factor) {
        // STANCE: Chân chạm đất, kéo từ TRƯỚC về SAU
        float stance_ratio = leg_phase / duty_factor;
        pos.x = base_x + step_length/2.0f - stance_ratio * step_length;
        pos.y = base_y;
        pos.z = base_z;
    } else {
        // SWING: Chân nhấc lên, đưa từ SAU ra TRƯỚC
        float swing_ratio = (leg_phase - duty_factor) / (1.0f - duty_factor);
        pos.x = base_x - step_length/2.0f + swing_ratio * step_length;
        pos.y = base_y;
        
        // Quỹ đạo parabol
        pos.z = base_z + step_height * 4.0f * swing_ratio * (1.0f - swing_ratio);
    }
    
    return pos;
}

void trot_gait_walk(int num_cycles) 
{
    const float step_length = 0.06f;   // 6cm
    const float step_height = 0.03f;   // 
    const float cycle_time = 1.1f;     // 1.1 giây/chu kỳ
    const float duty_factor = 0.65f;   // 65% stance, 40% swing
    const int steps_per_cycle = 35;    // 35 bước/chu kỳ
    const int delay_ms = (int)(cycle_time * 1000.0f / steps_per_cycle); // ~26ms
    
    int total_steps = num_cycles * steps_per_cycle;
    
    for (int step = 0; step < total_steps; step++) {
        // Tính phase (0 → 1)
        float phase = (float)(step % steps_per_cycle) / (float)steps_per_cycle;
        
        // Tính vị trí 4 chân
        FootPos foot[4];
        for (int leg = 0; leg < 4; leg++) {
            foot[leg] = get_foot_position(leg, phase, step_length, 
                                          step_height, duty_factor);
        }
        
        // Tính IK cho 4 chân
        float theta[4][3];  // 4 chân x 3 góc
        
        // LF (leg 0) - Left
        leg_IK_calc(foot[0].x, foot[0].y, foot[0].z, false, theta[0]);
        
        // RF (leg 1) - Right  
        leg_IK_calc(foot[1].x, foot[1].y, foot[1].z, true, theta[1]);
        
        // LB (leg 2) - Left
        leg_IK_calc(foot[2].x, foot[2].y, foot[2].z, false, theta[2]);
        
        // RB (leg 3) - Right
        leg_IK_calc(foot[3].x, foot[3].y, foot[3].z, true, theta[3]);
        
        // Cập nhật vào mảng deg[12]
        int deg[12];
        
        // LF: servo 0,1,2
        deg[0] = (int)(theta[0][0] + 0.5f);
        deg[1] = (int)(theta[0][1] + 0.5f);
        deg[2] = (int)(theta[0][2] + 0.5f);
        
        // RF: servo 3,4,5
        deg[3] = (int)(theta[1][0] + 0.5f);
        deg[4] = (int)(theta[1][1] + 0.5f);
        deg[5] = (int)(theta[1][2] + 0.5f);
        
        // LB: servo 6,7,8
        deg[6] = (int)(theta[2][0] + 0.5f);
        deg[7] = (int)(theta[2][1] + 0.5f);
        deg[8] = (int)(theta[2][2] + 0.5f);
        
        // RB: servo 9,10,11
        deg[9] = (int)(theta[3][0] + 0.5f);
        deg[10] = (int)(theta[3][1] + 0.5f);
        deg[11] = (int)(theta[3][2] + 0.5f);
        
        // Gửi lệnh đến servo (KHÔNG dùng Smooth_Move vì đã chia nhỏ)
        // Dùng Set_Target_Angles + Update_All_Servos thay vì Smooth_Movex
        python_to_stm(deg, logan_angle);
        for (int i = 0; i < NUM_SERVOS; i++) {
            target_angles[i] = logan_angle[i];
            current_angles[i] = logan_angle[i];  // Cập nhật ngay
            Servo_SetAngle(i, logan_angle[i]);
        }
        
        HAL_Delay(22);
    }
}

/*
*************************** TROT GAIT - 4 LEGS ***************************
*/



/*
*************************** FUNCTION CALCULATE KINEMATICS ***************************
*/

int force_variable[12] = {0,0,0,0,-4,-43, 0,4,-43,0,-4,-43};

/*
	KINEMATICS BY LOGAN
*/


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
  /* USER CODE BEGIN 2 */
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
	leg_IK_calc(0.0, 0.03, -0.18, false, theta_real);
	float theta_cc[3];
	for(int i=0; i<3; i++){
		if(theta_real[i]>=0){
			theta_cc[i] = theta_real[i]+0.5;
		}else{
			theta_cc[i] = theta_real[i]-0.5;
		}
		force_variable[i] = (int)(theta_cc[i]);
	}
	HAL_Delay(1000);
	for (int i = 0; i < NUM_SERVOS; i++) {
		Servo_SetAngle(i, home_stm[i]);
	}
	HAL_Delay(1000);
	Smooth_Move_All(force_variable);
	HAL_Delay(500);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//    gait_leg_LF_walk();
//		gait_leg_RB_walk();
//		gait_leg_RF_walk();
//		gait_leg_LB_walk();
		trot_gait_walk(3);  // Đi 3 chu kỳ
//    trot_gait_walk_stable(3);  // Trot với body sway
//    HAL_Delay(200);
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
