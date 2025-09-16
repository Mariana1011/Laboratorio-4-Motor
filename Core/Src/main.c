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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"   // para imprimir por USB
#include <stdio.h>         // snprintf
#include <string.h>        // strlen
#include <stdbool.h>       // bool, true/false
#include <stdint.h>        // uint32_t, uint8_t

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// ---- LCD I2C ----
#define LCD_ADDR   (0x27<<1)
#define LCD_EN     0x04
#define LCD_RW     0x02
#define LCD_RS     0x01
#define LCD_BL     0x08

// ---- FIFO para códigos IR ----
#define IR_FIFO_SZ 8   // potencia de 2: 8,16...

// ---- Encoder: cuentas por vuelta (CPS) ----
#define CPS  8   // <-- AJUSTA según tu rueda (p.ej., N=5 -> 20)

// ---- TB6612: helpers de PWM/dirección ----
static inline void pwm_set(uint8_t duty);
static inline void motor_stby(uint8_t on);
static inline void motor_dir_right(void);
static inline void motor_dir_left(void);
static inline void motor_brake_soft(void);

// ---- RAW IR logger ----
#define RAW_MAX 120

// --- Decoder genérico por umbral (µs) ---
#define GEN_GAP_NEWFRAME   12000   // gap >12 ms -> nueva trama (ajústalo 10–20 ms)
#define GEN_MARK_MIN         200   // mark mínimo válido
#define GEN_MARK_MAX        1200   // mark máximo válido
#define GEN_SPACE_THRESHOLD 1000   // space < 1000 => '0' ; >=1000 => '1' (ajústalo)
#define GEN_MIN_BITS          12   // mínimo de bits válidos para “aceptar” una trama


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

// --- IR: FIFO + estado del decodificador NEC ---
static volatile uint32_t ir_fifo[IR_FIFO_SZ];
static volatile uint8_t  ir_head = 0;
static volatile uint8_t  ir_tail = 0;

static volatile uint32_t ir_last = 0;   // timestamp último flanco (µs)
static volatile uint8_t  ir_half = 0;   // 0=mark, 1=space
static volatile uint8_t  ir_bits = 0;   // bits acumulados
static volatile uint32_t ir_data = 0;   // dato en construcción

// Estado de la app
static volatile int16_t  enc_last = 0;
static volatile int32_t  enc_acc  = 0;
static volatile float    g_rpm    = 0;
static volatile int8_t   g_dir    = 0;        // -1,0,+1
static volatile int32_t  g_halfturns = 0;     // medias vueltas (180°)
static volatile uint32_t g_ms = 0;
static volatile uint32_t g_last_ir = 0;  // último código decodificado
static uint8_t g_duty = 0;               // duty actual
static volatile int8_t g_dir_win = 0;   // dirección calculada por ventana (L=-1,0,+1=R)

static uint8_t tx_on = 0;                     // telemetría
static const char *g_cmd_name = "";       // texto a LCD
static float rpm_filt = 0.0f;

static volatile uint32_t raw_buf[RAW_MAX];
static volatile uint16_t raw_n = 0;
static volatile uint8_t  raw_frame_ready = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

// IR FIFO + utilidades de impresión
static inline void ir_fifo_push(uint32_t code);
bool IR_GetHex(uint32_t *code);
void IR_PrintIfAny(void);

// LCD (ya tienes I2C1): driver mínimo PCF8574+HD44780 4-bit
static void pcf8574_write(uint8_t v);
static void lcd_pulse(uint8_t v);
static void lcd_write4(uint8_t half, uint8_t rs);
static void lcd_cmd(uint8_t c);
static void lcd_data(uint8_t d);
static void lcd_init(void);
static void lcd_goto(uint8_t row, uint8_t col);
static void lcd_print(const char *s);

// función que mapea botones a acciones del motor
static void IR_HandleButtons(void);

// Telemetría CSV por USB CDC
static void tx_line(void);

static void IR_PrintRaw(void);


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USB_DEVICE_Init();


  /* USER CODE BEGIN 2 */

  // --- PWM TIM4 ---
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  pwm_set(0);

  // --- TB6612 ---
  motor_stby(1);
  motor_brake_soft();

  // --- Encoder TIM3 ---
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  enc_last = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);

  // --- IR TIM2 ---
  HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1);

  // --- LCD ---
  lcd_init();
  lcd_goto(0,0); lcd_print("Lab4");
  lcd_goto(1,0); lcd_print("D: ");
  HAL_Delay(250);

  // --- USB ---
  HAL_Delay(200);
  { char s[]="USB CDC OK\r\n"; CDC_Transmit_FS((uint8_t*)s, sizeof(s)-1); }

  /* USER CODE END 2 */


  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  IR_PrintRaw();

	  // 1) IR
	  IR_HandleButtons();

	  // 2) Mostrar en LCD
	  static uint32_t t_lcd=0;
	  if(HAL_GetTick()-t_lcd >= 50){
	    t_lcd = HAL_GetTick();

	    char l1[24], l2[24];             // buffers un poco más grandes
	    int rpm10 = (int)(g_rpm*10.0f + (g_rpm>=0?0.5f:-0.5f));  // fijo-punto 0.1
	    uint16_t ir_low16 = (uint16_t)(g_last_ir & 0xFFFFu);

	    // Línea 1: Duty y RPM (usar formatos enteros; ¡nada de %f!)
	    // g_duty = uint8_t  -> %u
	    // rpm10/10 y rpm10%10 -> %d
	    //snprintf(l1, sizeof l1, "D:%3u RPM:%3d.%1d ",
	    	//	g_cmd_name, rpm10/10, (rpm10>=0)?(rpm10%10):-(rpm10%10));
	    snprintf(l1, sizeof l1, "D:%-1s RPM:%3d.%1d ", g_cmd_name,rpm10/10, abs(rpm10%10));

	    // Línea 2: medias vueltas e IR (tipos: long y unsigned hex)
	    snprintf(l2, sizeof l2, "H:%ld IR:%04X ",
	             (long)g_halfturns, (unsigned)ir_low16);

	    lcd_goto(0,0); lcd_print(l1);
	    lcd_goto(1,0); lcd_print(l2);
	  }

	  // 3)  (t_ms,rpm,dir,halfturns)
	  tx_line();

	  // 4)
	  //IR_PrintIfAny();

	  HAL_Delay(10);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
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
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 96-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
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
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 2;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 4799;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, AIN1_Pin|AIN2_Pin|STBY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : AIN1_Pin AIN2_Pin STBY_Pin */
  GPIO_InitStruct.Pin = AIN1_Pin|AIN2_Pin|STBY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// ---- FIFO helpers ----
static inline void ir_fifo_push(uint32_t code){
  uint8_t next = (ir_head + 1) & (IR_FIFO_SZ - 1);
  if(next == ir_tail){ ir_tail = (ir_tail + 1) & (IR_FIFO_SZ - 1); }
  ir_fifo[ir_head] = code;
  ir_head = next;
}

bool IR_GetHex(uint32_t *code){
  bool got = false;
  __disable_irq();
  if(ir_tail != ir_head){
    *code = ir_fifo[ir_tail];
    ir_tail = (ir_tail + 1) & (IR_FIFO_SZ - 1);
    got = true;
  }
  __enable_irq();
  return got;
}

void IR_PrintIfAny(void){
  uint32_t c;
  if(IR_GetHex(&c)){
    char line[24];
    snprintf(line, sizeof line, "IR=0x%08lX\r\n", (unsigned long)c);
    CDC_Transmit_FS((uint8_t*)line, (uint16_t)strlen(line));
  }
}


// ---------- SYSTICK: 1 ms -> RPM y medias vueltas ----------
void HAL_IncTick(void){
  uwTick += uwTickFreq;   // HAL tick
  g_ms++;

  int16_t now = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
  int16_t d   = now - enc_last;
  enc_last = now;

  if(d>0) g_dir=+1; else if(d<0) g_dir=-1; else g_dir=0;

  enc_acc += d;

  static int32_t seg=0;
  seg += d;
  while(seg >= (CPS/2)){ g_halfturns++; seg -= (CPS/2); }
  while(seg <= -(CPS/2)){ g_halfturns--; seg += (CPS/2); }

  static uint8_t ms=0; ms++;
  if(ms>=100){ // o 50 si prefieres
    int32_t acc = enc_acc;                 // cachea antes de resetear
    float revs = (float)acc / (float)CPS;
    g_rpm = (revs/0.1f)*60.0f;             // si usas 50 ms: 0.05f
    g_dir_win = (acc>0)? +1 : (acc<0)? -1 : 0;  // dirección promedio de la ventana
    enc_acc=0; ms=0;
  }
  const float alpha = 0.3f;        // 0..1 (mayor = menos filtro)
  rpm_filt = alpha*g_rpm + (1.0f - alpha)*rpm_filt;
  g_rpm = rpm_filt;


}

static void IR_PrintRaw(void){
  if(!raw_frame_ready) return;
  raw_frame_ready = 0;

  // Encabezado legible
  CDC_Transmit_FS((uint8_t*)"RAW:", 4);
  for(uint16_t i=0;i<raw_n;i++){
    char s[12];
    int n = snprintf(s, sizeof s, "%lu,", (unsigned long)raw_buf[i]);
    CDC_Transmit_FS((uint8_t*)s, (uint16_t)n);
  }
  CDC_Transmit_FS((uint8_t*)"\r\n", 2);
}


void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim){
  if(htim->Instance==TIM2 && htim->Channel==HAL_TIM_ACTIVE_CHANNEL_1){
    // 1 tick = 1us (PSC=96-1). Leemos tiempo entre flancos:
    uint32_t now = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
    uint32_t w   = (now >= ir_last) ? (now - ir_last) : (0xFFFFFFFFu - ir_last + 1u + now);
    ir_last = now;

    // --- Detector de nueva trama por silencio largo ---
    if (w > GEN_GAP_NEWFRAME) {
      // Si veníamos acumulando bits y hay suficientes, empuja el código parcial
      if (ir_bits >= GEN_MIN_BITS) {
        ir_fifo_push(ir_data);
      }
      // Reset de estado para la siguiente trama
      ir_half = 0; ir_bits = 0; ir_data = 0;
      return;
    }

    // A partir de aquí, interpretamos alternando: MARK (corto) -> SPACE (codifica 0/1)
    if (!ir_half) {
      // Esperamos MARK: debe ser un pulso “corto”
      if (w < GEN_MARK_MIN || w > GEN_MARK_MAX) {
        // Si aparece algo fuera de rango, reseteamos “conservador”
        ir_half = 0; ir_bits = 0; ir_data = 0;
        return;
      }
      ir_half = 1;  // ahora viene el SPACE que define el bit
    } else {
      // SPACE: clasifica ‘0’/‘1’ por umbral de duración
      uint8_t bit = (w >= GEN_SPACE_THRESHOLD) ? 1u : 0u;
      ir_data = (ir_data << 1) | bit;
      ir_bits++;
      ir_half = 0;

      if (ir_bits == 32) {
        ir_fifo_push(ir_data);
        ir_bits = 0; ir_data = 0; ir_half = 0;
      }
    }
  }
}


// ---------- Mapeo de botones a motor ----------
static void IR_HandleButtons(void){
  uint32_t code;
  if(!IR_GetHex(&code)) return;
  g_last_ir = code; // para pantalla y CSV

  switch(code){

  	  case 0x04FBB847:  // TX ON
  		  tx_on = 1;
  		  g_cmd_name = "TN";
  		  { char s[]="TXON\r\n"; CDC_Transmit_FS((uint8_t*)s, sizeof(s)-1); }
  		  break;

  	  case 0x04FB906F:  // TX OFF
  		  tx_on = 0;
  		  g_cmd_name = "TF";
  		  { char s[]="TXOFF\r\n"; CDC_Transmit_FS((uint8_t*)s, sizeof(s)-1); }
  		  break;

  	  case 0x04FBC03F:
  		  motor_dir_left(); pwm_set(100); g_cmd_name="L";
  		  //{ char s[]="LEFT\r\n"; CDC_Transmit_FS((uint8_t*)s, sizeof(s)-1); }
  		  break;

  	  case 0x04FB00FF:
  		  motor_dir_right(); pwm_set(100); g_cmd_name="R";
  		  //{ char s[]="RIGHT\r\n"; CDC_Transmit_FS((uint8_t*)s, sizeof(s)-1); }
  		  break;

  	  case 0x04FBF807:
  		  pwm_set(0); motor_brake_soft(); g_cmd_name="0";
  		  //{ char s[]="STOP\r\n"; CDC_Transmit_FS((uint8_t*)s, sizeof(s)-1); }
  		  break;

    case 0xFFFFFFFF:
      break;

    default:

      break;
  }
}


// ---------- TB6612 ----------
static inline void pwm_set(uint8_t duty){
  if(duty>100) duty=100;
  g_duty = duty;
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim4);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, (arr+1)*duty/100);
}

static inline void motor_stby(uint8_t on){
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, on?GPIO_PIN_SET:GPIO_PIN_RESET);
}
static inline void motor_dir_right(void){
  HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
}
static inline void motor_dir_left(void){
  HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
}
static inline void motor_brake_soft(void){
  HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
}


// ---------- LCD ----------
static void pcf8574_write(uint8_t v){ HAL_I2C_Master_Transmit(&hi2c1, LCD_ADDR, &v, 1, 20); }
static void lcd_pulse(uint8_t v){ pcf8574_write(v | LCD_BL | LCD_EN); HAL_Delay(1); pcf8574_write((v | LCD_BL) & ~LCD_EN); HAL_Delay(1); }
static void lcd_write4(uint8_t half, uint8_t rs){
  uint8_t b = (half & 0xF0) | (rs?LCD_RS:0);
  lcd_pulse(b);
}
static void lcd_cmd(uint8_t c){ lcd_write4(c,0); lcd_write4(c<<4,0); }
static void lcd_data(uint8_t d){ lcd_write4(d,1); lcd_write4(d<<4,1); }
static void lcd_init(void){
  HAL_Delay(50);
  lcd_write4(0x30,0); HAL_Delay(5);
  lcd_write4(0x30,0); HAL_Delay(1);
  lcd_write4(0x20,0);
  lcd_cmd(0x28); lcd_cmd(0x0C); lcd_cmd(0x06); lcd_cmd(0x01); HAL_Delay(2);
}
static void lcd_goto(uint8_t row, uint8_t col){
  const uint8_t base[2]={0x00,0x40};
  lcd_cmd(0x80 | (base[row] + col));
}
static void lcd_print(const char *s){ while(*s) lcd_data((uint8_t)*s++); }

// ---------- Telemetría CSV ----------
static void tx_line(void){
  static uint8_t header_sent = 0;
  if(!tx_on) { header_sent = 0; return; }

  if(!header_sent){
    const char *hdr = "t_ms,rpm,dir,halfturns,ir_hex,duty\r\n";
    CDC_Transmit_FS((uint8_t*)hdr, (uint16_t)strlen(hdr));
    header_sent = 1;
  }

  char dirc = (g_dir_win>0)?'R':((g_dir_win<0)?'L':'0');

  // rpm en fijo-punto:
  int rpm10 = (int)(g_rpm*10.0f + (g_rpm>=0?0.5f:-0.5f));

  char buf[96];
  int n = snprintf(buf, sizeof buf,
                   "%lu,%d.%d,%c,%ld,0x%08lX,%u\r\n",
                   (unsigned long)g_ms,
                   rpm10/10, (rpm10>=0)?(rpm10%10):-(rpm10%10),
                   dirc,
                   (long)g_halfturns,
                   (unsigned long)g_last_ir,
                   (unsigned)g_duty);
  CDC_Transmit_FS((uint8_t*)buf, (uint16_t)n);


}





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
