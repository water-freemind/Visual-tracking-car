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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "OLED.h"
#include "motor.h"
#include "upper.h"
#include "jy62.h"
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

/* USER CODE BEGIN PV */
uint16_t Key_flag;
uint16_t Key_status;
int16_t EncoderL,EncoderR;
extern volatile float yaw_angle;
extern int speedL,speedR;
extern int pwmL,pwmR;
int16_t MV_data_1 = 0;
int16_t MV_data_2 = 0;
int16_t MV_data_3 = 0;
int16_t MV_data_4 = 0;
int16_t MV_data_5 = 0;
int16_t MV_data_6 = 0;
int16_t MV_data_7 = 0;
// 在全局变量区域添加
typedef enum {
    LED_OFF = 0,        // 常灭
    LED_ON = 1,         // 常亮  
    LED_SLOW_BLINK = 2, // 慢闪
    LED_FAST_BLINK = 3  // 快闪
} LED_State_t;

volatile LED_State_t led_state;
//里程数从开始运行到环岛的编码器脉冲计数
int distance = 0;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int base_pwm = 1100;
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
  MX_TIM3_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  JY62_UART4_Init();//初始化JY62
  OLED_Init();//OLED初始化+清屏幕
  OLED_Clear();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    //OLED显示数据
    OLED_ShowString(0, 0, "Round:", OLED_6X8);
    OLED_ShowNum(36, 0, MV_data_1,1, OLED_6X8);
    OLED_ShowChar(42, 0, '/', OLED_6X8);
    OLED_ShowNum(48, 0, MV_data_2,1, OLED_6X8);

    OLED_ShowString(0, 10, "Huandao:", OLED_6X8);
    OLED_ShowNum(48, 10, MV_data_3,1, OLED_6X8);
    OLED_ShowChar(54, 10, '/', OLED_6X8);
    OLED_ShowNum(60, 10, MV_data_4,1, OLED_6X8);

    OLED_ShowString(0, 20, "Dis_err:", OLED_6X8);
    OLED_ShowFloatNum(48, 20, MV_data_5, 3, 2, OLED_6X8);

    OLED_ShowString(0, 30, "start:", OLED_6X8);
    OLED_ShowNum(36, 30, MV_data_6, 1, OLED_6X8);

    OLED_ShowString(0, 40, "huandaoF:", OLED_6X8);
    OLED_ShowNum(54, 40, MV_data_7, 1, OLED_6X8);

    OLED_ShowString(0, 50, "distance:", OLED_6X8);
    OLED_ShowNum(54, 50, distance, 12, OLED_6X8);

    OLED_Update();//显示任何东西都需要更新OLED数据，不然无法显示

    //当K230开始发送误差值时开始循迹
    if (MV_data_5 != 0 )//&& MV_data_1 != MV_data_2
    {
      xunji();
    }
    // if(MV_data_1 == MV_data_2){
    //   load_pwm('R',0);
    //   load_pwm('L',0);
    // }
    //根据进入环岛的标志位切换LED状态----每圈跑完之后K230清零
    switch (MV_data_7)
    {
      case 1:led_state = LED_OFF;break;
      case 2:led_state = LED_SLOW_BLINK;break;
      case 3:led_state = LED_FAST_BLINK;break;
      case 4:led_state = LED_ON;break;
    default:
      break;
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    UP_SendData(pwmL,pwmR,MV_data_5);//向上位机发送编码器数据以及偏航角角度值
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
#ifdef USE_FULL_ASSERT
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
