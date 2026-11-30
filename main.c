/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include <string.h>   // memcpy, strcpy, strcmp, strncmp
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// Longest message line we accept from Node A, not counting '\n'.
// "M:" + a 16-char LCD line = 18, so 32 leaves headroom.
#define BT_LINE_MAX  32

// PI11 must read the same level for this long before we believe it.
// Mechanical buttons "bounce" (flicker on/off) for a few ms when pressed.
#define BTN_DEBOUNCE_MS  30

// Passive buzzer on PB4 = TIM3 CH1 PWM (same buzzer + settings as Lab 5).
// TIM3 ticks at 1 MHz (16 MHz HSI / (Prescaler 15 + 1)).
// The timer always runs; "off" just sets the duty cycle to 0%.
#define BUZZER_PERIOD  250                                // 1 MHz / 250 = 4 kHz (loudest in Lab 5)
#define BUZZER_ON()    (TIM3->CCR1 = BUZZER_PERIOD / 2)   // 50% duty -> tone
#define BUZZER_OFF()   (TIM3->CCR1 = 0)                   // 0% duty  -> silent

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

// I like these one-line macros
#define EN_HIGH()   (HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET))
#define EN_LOW()    (HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET))

// I still like these one-line macros
#define RS_HIGH()   (HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET))
#define RS_LOW()    (HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET))

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */

static char* super_secret_awesome_code = "5678";

/* ---------------- Buzzer pattern player (non-blocking) -----------------
 * A pattern is a list of durations in ms. Steps alternate:
 *   index 0 = ON, 1 = OFF, 2 = ON, 3 = OFF, ...
 * Buzzer_Update() (called every main-loop pass) advances through it.
 */
static const uint16_t BEEP_DOUBLE[] = { 100, 100, 100 };  // beep, gap, beep
static const uint16_t BEEP_ALARM[]  = { 1000 };           // one continuous 1-second tone

static const uint16_t *buzz_pattern = NULL;  // NULL = nothing playing
static uint8_t  buzz_steps      = 0;         // number of entries in the pattern
static uint8_t  buzz_index      = 0;         // which step we're on
static uint32_t buzz_step_start = 0;         // HAL_GetTick() when this step began

/* ---------------- Bluetooth UART receive (USART6) ----------------------
 * Only the UART callbacks (ISR side) touch these first four.
 */
static uint8_t rx_byte;                    // HAL drops each received byte here
static char    rx_build[BT_LINE_MAX + 1];  // line being assembled, byte by byte
static uint8_t rx_len = 0;                 // chars currently in rx_build
static uint8_t rx_discarding = 0;          // 1 = bad/too-long line, skip to next '\n'
static char *system_status = "SYSTEM LOCKED";

/* Hand-off from ISR to main loop.
 * ISR writes rx_line then sets line_ready = 1.
 * Main loop copies rx_line out, then clears line_ready = 0.
 * While line_ready == 1 the ISR will NOT touch rx_line.
 */
static char             rx_line[BT_LINE_MAX + 1];
static volatile uint8_t line_ready = 0;

/* Debug counters - watch these in the debugger's Live Expressions view */
static volatile uint32_t bt_lines_received = 0;
static volatile uint32_t bt_lines_dropped  = 0;  // main loop busy, or line too long
static volatile uint32_t bt_uart_errors    = 0;  // overrun / framing / noise

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */

// Bluetooth messaging (bodies in USER CODE 4)
static void BT_SendStatus(uint8_t code);
static void BT_HandleLine(const char *line);
static void On_PinMessage(const char *pin);
static void On_ClearMessage(void);
static void On_TextMessage(const char *text);
static void On_UnknownMessage(const char *line);

// PI11 local override button (bodies in USER CODE 4)
static uint8_t Button_PressedEvent(void);
static void On_OverrideButton(void);

// Buzzer (bodies in USER CODE 4)
static void Buzzer_Init(void);
static void Buzzer_Play(const uint16_t *pattern, uint8_t steps);
static void Buzzer_Stop(void);
static void Buzzer_Update(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void LCD_Nibble(uint8_t data, uint8_t regsel) {
	if (regsel) {
		RS_HIGH();
	} else {
		RS_LOW();
	}

	// Configure each bit:
	if (data & 0x01) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
	} else {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
	}

	if (data & 0x02) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
	} else {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
	}

	if (data & 0x04) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
	} else {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
	}

	if (data & 0x08) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
	} else {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
	}

	// Cycle Enable pulse to latch!

	EN_HIGH();
	HAL_Delay(2); // Setup time is 1 ms
	EN_LOW(); // LATCH!
	HAL_Delay(2);
}

// Interrupts are blocked while a byte is sent so an ISR can't split the two nibbles
// (that knocks the LCD out of 4-bit sync). PRIMASK is restored, not just re-enabled,
// so this also works when called from inside an ISR.
void LCD_Cmd(uint8_t cmd) {
	LCD_Nibble(cmd >> 4, 0);
	LCD_Nibble(cmd & 0x0F, 0);
}

void LCD_Data(uint8_t cmd) {
	LCD_Nibble(cmd >> 4, 1);
	LCD_Nibble(cmd & 0x0F, 1);
}

void LCD_Initialize(void) {
	// Wait for VDD stability
	HAL_Delay(100);

	// HD44780 4-bit mode
	LCD_Nibble(0x03, 0);
	HAL_Delay(10);
	LCD_Nibble(0x03, 0);
	HAL_Delay(2);
	LCD_Nibble(0x03, 0);
	HAL_Delay(2);

	LCD_Nibble(0x02, 0);
	HAL_Delay(2);

	// Now that the LCD is in 4-bit mode, initialize commands!
	LCD_Cmd(0x28); // 4-bit mode configuration
	LCD_Cmd(0x0C); // Display ON, hide cursor
	LCD_Cmd(0x06); // Increment write address
	LCD_Cmd(0x01); // Execute clear layout
	HAL_Delay(5);
}

// Send each character through and do pointer arithmetic
void LCD_DisplayString(char *line2) {
    LCD_Cmd(0x01); // Execute clear layout

    char *line1 = system_status;

	while (*line1) {
		LCD_Data(*line1++);
	}

	LCD_Cmd(0xC0); // Set cursor to line 2
	while (*line2) {
		LCD_Data(*line2++);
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  Buzzer_Init();   // give TIM3 a real 4 kHz period, start silent

  LCD_Initialize();
  LCD_DisplayString("");

  // Arm the FIRST 1-byte receive. Returns immediately (does not wait).
  // From here on, HAL_UART_RxCpltCallback re-arms itself after every byte.
  HAL_UART_Receive_IT(&huart6, &rx_byte, 1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // ---- Event: a complete Bluetooth line arrived (set by the UART ISR) ----
    if (line_ready)
    {
      char line[BT_LINE_MAX + 1];
      strcpy(line, rx_line);   // copy out first...
      line_ready = 0;          // ...then release the slot so the ISR can fill it again
      BT_HandleLine(line);     // slow work (LCD, buzzer, replies) happens HERE, not in the ISR
    }

    // ---- Event: PI11 override button pressed (polled + debounced) ----
    if (Button_PressedEvent())   // true ONCE per physical press
    {
      On_OverrideButton();
    }

    // ---- Time event: advance the buzzer pattern (beep -> gap -> beep ...) ----
    Buzzer_Update();

    // Everything in this loop must be non-blocking so the checks above
    // keep running.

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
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
  htim3.Init.Prescaler = 15;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 0;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  sConfigOC.Pulse = 142;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  huart6.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart6.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOI_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15|GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOI, GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB8 PB9 PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA15 PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_15|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PI1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOI, &GPIO_InitStruct);

  /*Configure GPIO pin : PI11 */
  GPIO_InitStruct.Pin = GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOI, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ======================================================================
 *  UART ISR SIDE - runs inside USART6_IRQHandler (stm32f7xx_it.c)
 *
 *  RULES: no HAL_Delay (SysTick is priority 15, USART6 is 0 -> HAL_Delay
 *  would never return), no LCD calls (they use HAL_Delay), no transmits.
 *  Just: store the byte, flag complete lines, re-arm.
 * ====================================================================== */

/* Called once per received byte (we always ask for exactly 1 byte). */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART6)          // every UART shares this callback
    return;

  if (rx_byte == '\n')                    // ---- end of a message line ----
  {
    if (!rx_discarding && rx_len > 0)
    {
      if (!line_ready)                    // main loop took the previous line
      {
        memcpy(rx_line, rx_build, rx_len);
        rx_line[rx_len] = '\0';
        line_ready = 1;                   // <-- the "event" the main loop sees
        bt_lines_received++;
      }
      else
      {
        bt_lines_dropped++;               // main loop hasn't taken the last one yet
      }
    }
    rx_len = 0;                           // start fresh for the next line
    rx_discarding = 0;
  }
  else if (rx_byte != '\r')               // ignore CR if a terminal sends CR+LF
  {
    if (rx_discarding)
    {
      // skipping the rest of a bad line until '\n'
    }
    else if (rx_len < BT_LINE_MAX)
    {
      rx_build[rx_len++] = (char)rx_byte; // append
    }
    else
    {
      rx_discarding = 1;                  // too long - throw the whole line away
      bt_lines_dropped++;
    }
  }

  // RE-ARM on EVERY path - each call only listens for ONE byte.
  HAL_UART_Receive_IT(&huart6, &rx_byte, 1);
}

/* Called by HAL on UART errors. On OVERRUN, HAL has already CANCELLED the
 * pending receive (see HAL_UART_IRQHandler) - without the re-arm below,
 * Node B would go deaf permanently (same failure as the prelab bridge). */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART6)
    return;

  bt_uart_errors++;
  rx_len = 0;           // the partial line is probably corrupted...
  rx_discarding = 1;    // ...so skip whatever is left of it until '\n'

  // Restart reception. If reception is somehow still active (non-blocking
  // error types), this just returns HAL_BUSY - harmless.
  HAL_UART_Receive_IT(&huart6, &rx_byte, 1);
}

/* ======================================================================
 *  MAIN-LOOP SIDE - called from while(1), so delays / LCD / transmit are OK
 * ====================================================================== */

/* Send a status reply to Node A: 'G', 'D', or 'A', followed by '\n'.
 * Blocking, ~2 ms at 9600 baud. Main loop only - never from a callback. */
static void BT_SendStatus(uint8_t code)
{
  uint8_t msg[2] = { code, '\n' };
  HAL_UART_Transmit(&huart6, msg, sizeof(msg), 10);
}

/* Route one complete line (no '\n', NUL-terminated) by its message type.
 * Packet formats from the Lab 6 spec:
 *     "P:1234"  PIN entry          -> On_PinMessage("1234")
 *     "C"       reset/clear        -> On_ClearMessage()
 *     "M:HELP"  quick-status text  -> On_TextMessage("HELP")
 */
static void BT_HandleLine(const char *line)
{
  if (strncmp(line, "P:", 2) == 0)
  {
    On_PinMessage(line + 2);          // pointer to the part after "P:"
  }
  else if (strcmp(line, "C") == 0)
  {
    On_ClearMessage();
  }
  else if (strncmp(line, "M:", 2) == 0)
  {
    On_TextMessage(line + 2);         // pointer to the part after "M:"
  }
  else
  {
    On_UnknownMessage(line);
  }
}

/* ----------------------------------------------------------------------
 *  MESSAGE HANDLERS - this is where YOUR state machine plugs in.
 *  The bodies below are TEST PLACEHOLDERS: they only show what arrived on
 *  the LCD so you can confirm the UART path works end to end. Replace them
 *  with your FSM logic (PIN check, state changes, buzzer, LED, and
 *  BT_SendStatus('G' / 'D' / 'A') replies).
 * ---------------------------------------------------------------------- */

static void On_PinMessage(const char *pin)
{
    char dest[50] = "RX PIN: ";

    strcat(dest, (char *)pin);

    uint8_t granted = (strcmp(pin, super_secret_awesome_code) == 0);

    if (!granted) {
    	HAL_GPIO_WritePin(GPIOI, GPIO_PIN_1, GPIO_PIN_RESET); // a denied PIN after a grant re-locks: LED off
    	system_status = "ACCESS DENIED!";
    	BT_SendStatus('D');
    } else {
    	HAL_GPIO_WritePin(GPIOI, GPIO_PIN_1, GPIO_PIN_SET);
    	system_status = "ACCESS GRANTED!";
    	BT_SendStatus('G');
    }
  LCD_DisplayString(dest);

  // Start the sound AFTER the LCD update: LCD_DisplayString blocks for
  // ~200+ ms (HAL_Delay per nibble), and Buzzer_Update() can't run during
  // it - starting first would stretch the first 100 ms beep.
  if (granted)
    Buzzer_Play(BEEP_DOUBLE, sizeof BEEP_DOUBLE / sizeof BEEP_DOUBLE[0]);
  else
    Buzzer_Play(BEEP_ALARM, sizeof BEEP_ALARM / sizeof BEEP_ALARM[0]);
}

static void On_ClearMessage(void)
{
	HAL_GPIO_WritePin(GPIOI, GPIO_PIN_1, GPIO_PIN_RESET);  // "SYSTEM LOCKED" -> LED off
	system_status = "SYSTEM LOCKED";
  LCD_DisplayString("RX CLEAR");
}

static void On_TextMessage(const char *text)
{
  // "RX MSG:"
    char dest[50] = "RX MSG:";

   strcat(dest, (char *)text);
  LCD_DisplayString(dest);
}

static void On_UnknownMessage(const char *line)
{
  // Garbled or unexpected packet - decide whether to ignore or report it
  // "RX ???:"
    char dest[50] = "RX ???:";

   strcat(dest, (char *)line);
  LCD_DisplayString(dest);
}

/* ======================================================================
 *  PI11 LOCAL OVERRIDE BUTTON  (main-loop side, polled)
 * ====================================================================== */

/* Non-blocking debounced edge detector. Call it on EVERY loop pass.
 * Returns 1 exactly once per press (the released -> pressed edge), after
 * the pin has held steady for BTN_DEBOUNCE_MS. Returns 0 otherwise.
 *
 * PI11 (blue B1 button) is active-high on the F746-DISCO:
 *   GPIO_PIN_SET = pressed, GPIO_PIN_RESET = released.
 *
 *          raw pin:  ___|‾|_|‾‾|_|‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾|_____
 *                       └─bounce─┘
 *   last_change_ms:              ^ (restarts on every flicker)
 *   stable level:   ____________________|‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾|____
 *                                       ^ 30 ms of steady HIGH -> return 1
 */
static uint8_t Button_PressedEvent(void)
{
  // 'static' locals keep their values between calls (like globals, but private)
  static GPIO_PinState stable_level   = GPIO_PIN_RESET; // what we currently believe
  static GPIO_PinState last_raw       = GPIO_PIN_RESET; // last thing the pin read
  static uint32_t      last_change_ms = 0;              // when last_raw last changed

  GPIO_PinState raw = HAL_GPIO_ReadPin(GPIOI, GPIO_PIN_11);
  uint32_t now = HAL_GetTick();

  if (raw != last_raw)
  {
    // Pin just moved (real press OR bounce) - restart the steady-time clock
    last_raw = raw;
    last_change_ms = now;
    return 0;
  }

  if (raw != stable_level && (now - last_change_ms) >= BTN_DEBOUNCE_MS)
  {
    // Pin has held a NEW level long enough - accept it
    stable_level = raw;

    if (stable_level == GPIO_PIN_SET)
      return 1;            // released -> pressed: this is the event
    // pressed -> released: accepted silently (no event on release)
  }

  return 0;
}

/* Spec: silence buzzer, reset LCD to "SYSTEM LOCKED", transmit 'A' to Node A.
 * Same actions from Locked or Unlocked (both of your FSM's PI11 arrows). */
static void On_OverrideButton(void)
{
  Buzzer_Stop();             // silence immediately (before the slow LCD update)
  HAL_GPIO_WritePin(GPIOI, GPIO_PIN_1, GPIO_PIN_RESET);

  system_status = "SYSTEM LOCKED";
  LCD_DisplayString("");     // line 1 = system_status, line 2 blank
  BT_SendStatus('A');        // emergency ack back to Node A
}

/* ======================================================================
 *  BUZZER (main-loop side, non-blocking)
 * ====================================================================== */

/* CubeMX has TIM3 Period = 0, which FREEZES the counter. With auto-reload
 * preload enabled, a new ARR only takes effect at the next update event -
 * which a frozen counter never produces. So: write ARR, then force an
 * update event (UG) to load it (and CCR1 = 0) into the live registers. */
static void Buzzer_Init(void)
{
  BUZZER_OFF();                                          // CCR1 = 0 (CubeMX set 142)
  __HAL_TIM_SET_AUTORELOAD(&htim3, BUZZER_PERIOD - 1);   // 250 ticks -> 4 kHz
  htim3.Instance->EGR = TIM_EGR_UG;                      // load ARR + CCR1 now
}

/* Start a pattern from step 0 (ON). Replaces whatever was playing. */
static void Buzzer_Play(const uint16_t *pattern, uint8_t steps)
{
  buzz_pattern    = pattern;
  buzz_steps      = steps;
  buzz_index      = 0;
  buzz_step_start = HAL_GetTick();
  BUZZER_ON();
}

/* Silence now and forget the pattern. */
static void Buzzer_Stop(void)
{
  buzz_pattern = NULL;
  BUZZER_OFF();
}

/* Call every main-loop pass. When the current step's time is up, move to
 * the next step (even index = ON, odd = OFF); after the last step, stop. */
static void Buzzer_Update(void)
{
  if (buzz_pattern == NULL)
    return;                                   // nothing playing

  uint32_t now = HAL_GetTick();
  if (now - buzz_step_start < buzz_pattern[buzz_index])
    return;                                   // current step still running

  buzz_index++;
  buzz_step_start = now;

  if (buzz_index >= buzz_steps)
  {
    Buzzer_Stop();                            // pattern finished
    return;
  }

  if ((buzz_index % 2) == 0)
    BUZZER_ON();
  else
    BUZZER_OFF();
}

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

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
