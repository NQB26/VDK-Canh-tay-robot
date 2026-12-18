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
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "xy_kinematics.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define SERVO_COUNT             6U
#define SERVO_MIN_PULSE_US      700U
#define SERVO_MAX_PULSE_US      2300U
#define SERIAL_LINE_SIZE        128U
#define FRAME_TIMEOUT_MS        200U
#define LINK_TIMEOUT_MS         500U
#define STEP_MS                 50U

/* Servo mapping: J1=base yaw; J2/J3/J5=planar XY chain; J4=wrist; J6=gripper. */
#define SERVO_BASE_YAW             0U
#define SERVO_XY_JOINT_1           1U  /* J2 */
#define SERVO_XY_JOINT_2           2U  /* J3 */
#define SERVO_WRIST_ROTATION       3U  /* J4: independent wrist rotation */
#define SERVO_XY_JOINT_3           4U  /* J5 */
#define SERVO_GRIPPER              5U  /* J6: independent gripper */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */

/* Each servo starts DISABLED. PWM is enabled only after its first command. */
static TIM_HandleTypeDef *const servo_timers[SERVO_COUNT] = {
  &htim3, &htim3, &htim3, &htim3, &htim4, &htim4
};
/* J1=TIM3_CH1, J2=TIM3_CH2, J3=TIM3_CH3, J4=TIM3_CH4,
 * J5=TIM4_CH1, J6=TIM4_CH2. */
static const uint32_t servo_channels[SERVO_COUNT] = {
  TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4,
  TIM_CHANNEL_1, TIM_CHANNEL_2
};
/* Adjust individually to match the real mechanical limits before assembly. */
/* These are software bounds, not measured mechanical stops. */
static const uint8_t servo_min_deg[SERVO_COUNT] = {0, 0, 0, 0, 0, 45};
static const uint8_t servo_max_deg[SERVO_COUNT] = {180, 180, 180, 180, 180, 135};
static uint8_t servo_enabled[SERVO_COUNT] = {0};
/* Logical angles. J3 starts at 120 so its first pulse still drives the
 * same 60-degree shaft position as before the mounting correction. */
#define INITIAL_JOINT_ANGLES {90, 135, 120, 90, 60, 90}
static uint8_t servo_current_deg[SERVO_COUNT] = INITIAL_JOINT_ANGLES;
static uint8_t servo_target_deg[SERVO_COUNT] = INITIAL_JOINT_ANGLES;

/* Each RX interrupt owns the unfinished line and publishes complete frames.
 * One spare slot distinguishes empty from full. TX buffers stay valid until
 * HAL finishes transmitting, even if the caller used a local reply array. */
#define RX_SLOTS 5U
#define TX_SIZE 512U
typedef struct
{
  char data[SERIAL_LINE_SIZE];
  uint32_t received;
} Frame;

typedef struct
{
  Frame slots[RX_SLOTS];
  volatile uint8_t head, tail, fault;
  uint8_t length, discard;
  uint32_t last_byte;
} Receiver;

typedef struct
{
  uint8_t bytes[TX_SIZE];
  uint16_t head, tail, active;
} Transmitter;

static Receiver pc_rx;
static Transmitter pc_tx;
static uint8_t serial_rx_byte;
static const uint8_t planar[3] = {SERVO_XY_JOINT_1, SERVO_XY_JOINT_2, SERVO_XY_JOINT_3};
static struct
{
  uint8_t start[SERVO_COUNT];
  uint8_t step, steps;
  uint32_t last_step, last_keep;
} motion;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void DiscardPending(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Foreground only. Drop a whole reply on TX overload, never block RX or motion. */
static void QueueReply(Transmitter *tx, const char *text)
{
  size_t free_bytes = (tx->tail + TX_SIZE - tx->head - 1U) % TX_SIZE;
  if (strlen(text) > free_bytes) return;
  while (*text)
  {
    tx->bytes[tx->head] = (uint8_t)*text++;
    tx->head = (tx->head + 1U) % TX_SIZE;
  }
}

static void PumpTx(Transmitter *tx, UART_HandleTypeDef *uart)
{
  if (uart->gState != HAL_UART_STATE_READY) return;
  tx->tail = (tx->tail + tx->active) % TX_SIZE;
  tx->active = 0U;
  if (tx->head == tx->tail) return;
  uint16_t n = tx->head > tx->tail ? (uint16_t)(tx->head - tx->tail) :
                                     (uint16_t)(TX_SIZE - tx->tail);
  if (HAL_UART_Transmit_IT(uart, tx->bytes + tx->tail, n) == HAL_OK)
    tx->active = n;
}

static void Reply(const char *text)
{
  QueueReply(&pc_tx, text);
}

static void Hold(void)
{
  motion.steps = 0U;
  memcpy(servo_target_deg, servo_current_deg, sizeof servo_target_deg);
}

static void Report(const char *prefix)
{
  const uint8_t *q = servo_current_deg;
  Point tip = ForwardXY(q[1], q[2], q[4]);
  long x = lroundf(tip.x*10), y = lroundf(tip.y*10);
  unsigned mask = 0U;
  for (unsigned i = 0; i < SERVO_COUNT; ++i) mask |= servo_enabled[i] << i;
  char line[128];
  snprintf(line, sizeof line,
           "%s X=%s%ld.%ld Y=%s%ld.%ld mm J=%u,%u,%u,%u,%u,%u PWM=0x%02X %s\r\n",
           prefix, x<0?"-":"", labs(x)/10, labs(x)%10, y<0?"-":"", labs(y)/10, labs(y)%10,
           (unsigned)q[0], (unsigned)q[1], (unsigned)q[2], (unsigned)q[3],
           (unsigned)q[4], (unsigned)q[5], mask, motion.steps ? "MOVING" : "IDLE");
  Reply(line);
}

static void Servo_WriteAngle(uint8_t index, uint8_t angle)
{
  /* J3 is mounted in reverse. Mirror only at the PWM boundary so the
   * kinematics, interpolation, UART commands and STATUS share one frame. */
  if (index == SERVO_XY_JOINT_2)
    angle = (uint8_t)(180U - angle);

  /* TIM3/TIM4 tick at 1 MHz: one compare count = 1 microsecond. */
  uint32_t pulse = SERVO_MIN_PULSE_US +
    ((uint32_t)angle * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) + 90U) / 180U;
  __HAL_TIM_SET_COMPARE(servo_timers[index], servo_channels[index], pulse);
}

static uint8_t Servo_Enable(uint8_t index)
{
  if (servo_enabled[index])
    return 1U;

  /* Start with the last software-known angle; the real pose is not sensed. */
  Servo_WriteAngle(index, servo_current_deg[index]);
  if (HAL_TIM_PWM_Start(servo_timers[index], servo_channels[index]) != HAL_OK)
    return 0U;

  servo_enabled[index] = 1U;
  return 1U;
}

/* Start a group without leaving newly enabled channels running on failure. */
static uint8_t EnableGroup(uint8_t mask)
{
  uint8_t started = 0U;
  for (uint8_t i = 0; i < SERVO_COUNT; ++i)
  {
    if (!(mask & (1U << i)) || servo_enabled[i]) continue;
    if (!Servo_Enable(i))
    {
      for (uint8_t j = 0; j < i; ++j)
        if ((started & (1U << j)) &&
            HAL_TIM_PWM_Stop(servo_timers[j], servo_channels[j]) == HAL_OK)
          servo_enabled[j] = 0U;
      Hold();
      Reply("ERR PWM start failed\r\n");
      return 0U;
    }
    started |= (uint8_t)(1U << i);
  }
  return 1U;
}

/* Interpolate all selected joints over the same number of 50 ms ticks.
 * Unselected joints retain both their angle and PWM enable state. */
static void StartMove(const uint8_t target[SERVO_COUNT], uint8_t mask, uint32_t received)
{
  uint8_t steps = 0;
  for (unsigned i = 0; i < SERVO_COUNT; ++i)
  {
    if (target[i] < servo_min_deg[i] || target[i] > servo_max_deg[i])
    {
      Reply("ERR angle outside limits\r\n");
      return;
    }
    int delta = abs((int)target[i] - servo_current_deg[i]);
    if (delta > steps) steps = (uint8_t)delta;
  }
  /* A STOP or UART fault may have arrived during the inverse search. */
  if (pc_rx.fault || pc_rx.head != pc_rx.tail ||
      (uint32_t)(HAL_GetTick() - received) >= FRAME_TIMEOUT_MS)
  {
    Reply("ERR interrupted; retry\r\n");
    return;
  }
  if (!EnableGroup(mask)) return;
  memcpy(motion.start, servo_current_deg, SERVO_COUNT);
  memcpy(servo_target_deg, target, SERVO_COUNT);
  motion.step = 0;
  motion.steps = steps;
  motion.last_step = HAL_GetTick();
  motion.last_keep = received;
  if (steps) Reply("OK MOVING\r\n");
  else Report("DONE");
}

static void Servo_Update(void)
{
  uint32_t now = HAL_GetTick();
  if (!motion.steps) return;
  if ((uint32_t)(now-motion.last_keep) >= LINK_TIMEOUT_MS)
  {
    Hold();
    Reply("ERR UART timeout; holding\r\n");
    return;
  }
  if ((uint32_t)(now-motion.last_step) < STEP_MS) return;
  motion.last_step = now;
  ++motion.step;
  for (unsigned i = 0; i < SERVO_COUNT; ++i)
  {
    int delta = (int)servo_target_deg[i] - motion.start[i];
    int offset = (abs(delta)*motion.step + motion.steps/2) / motion.steps;
    uint8_t angle = (uint8_t)(motion.start[i] + (delta < 0 ? -offset : offset));
    if (servo_enabled[i] && servo_current_deg[i] != angle)
    {
      servo_current_deg[i] = angle;
      Servo_WriteAngle((uint8_t)i, angle);
    }
  }
  if (motion.step == motion.steps)
  {
    Hold();
    Report("DONE");
  }
}

/* Numbers are immediately range checked before any conversion to integers. */
static int Number(const char **cursor, float *value)
{
  const char *p = *cursor;
  while (*p == ' ') ++p;
  char *end;
  float v = strtof(p, &end);
  if (p == end || !isfinite(v)) return 0;
  *cursor = end;
  *value = v;
  return 1;
}

static void ProcessCommand(char *line, uint32_t received)
{
  while (*line == ' ') ++line;
  size_t n = strlen(line);
  while (n && line[n-1] == ' ') line[--n] = 0;
  if (!n) return;

  if (!strcmp(line,"STOP"))
  {
    DiscardPending();
    Hold();
    Report("OK STOP");
    return;
  }
  if (!strncmp(line,"OFF ",4))
  {
    int all = !strcmp(line+4,"ALL");
    if (!all && !(n == 5 && line[4] >= '1' && line[4] <= '6'))
    {
      Reply("ERR OFF 1..6 or OFF ALL\r\n");
      return;
    }
    DiscardPending();
    Hold();
    int failed = 0;
    for (int i = 0; i < (int)SERVO_COUNT; ++i)
    {
      if (!servo_enabled[i] || (!all && i != line[4]-'1')) continue;
      if (HAL_TIM_PWM_Stop(servo_timers[i],servo_channels[i]) == HAL_OK)
        servo_enabled[i] = 0U;
      else failed = 1;
    }
    Report(failed ? "ERR PWM stop" : "OK OFF");
    return;
  }
  if (!strcmp(line,"KEEP"))
  {
    if (motion.steps && (uint32_t)(received-motion.last_keep) < LINK_TIMEOUT_MS)
      motion.last_keep = received;
    return;
  }
  if (!strcmp(line,"PING")) { Reply("PONG XY1\r\n"); return; }
  if (!strcmp(line,"STATUS")) { Report("OK"); return; }
  if (!strcmp(line,"HELP"))
  {
    Reply("OK XY x_mm y_mm | J1 90 | J6 +5 | a,b,c,d,e,f | STATUS | STOP | OFF 1..6/ALL | KEEP\r\n");
    return;
  }
  if (motion.steps) { Reply("ERR busy; STOP first\r\n"); return; }

  uint8_t target[SERVO_COUNT];
  memcpy(target, servo_current_deg, sizeof target);
  if (!strncmp(line, "XY ", 3))
  {
    const char *p = line+3;
    Point goal;
    if (!Number(&p,&goal.x) || *p != ' ' || !Number(&p,&goal.y) || *p)
    {
      Reply("ERR XY x_mm y_mm\r\n");
      return;
    }
    uint8_t start[3], result[3];
    for (unsigned k=0; k<3; ++k)
    {
      start[k] = servo_current_deg[planar[k]];
      if (start[k] < XY_MIN_DEG || start[k] > XY_MAX_DEG)
      {
        Reply("ERR set J2/J3/J5 within 45..135 first\r\n");
        return;
      }
    }
    if (!SolveXY(goal,start,result))
    {
      Reply("ERR unreachable XY; holding\r\n");
      return;
    }
    uint8_t mask = 0U;
    for (unsigned k=0; k<3; ++k)
    {
      target[planar[k]] = result[k];
      mask |= (uint8_t)(1U << planar[k]);
    }
    StartMove(target,mask,received);
    return;
  }
  if (line[0]=='J' && line[1]>='1' && line[1]<='6' && line[2]==' ')
  {
    unsigned i = (unsigned)(line[1]-'1');
    const char *p = line+3;
    while (*p==' ') ++p;
    int relative = *p=='+' || *p=='-';
    float v;
    if (!Number(&p,&v) || *p) { Reply("ERR joint format\r\n"); return; }
    if (relative) v += servo_current_deg[i];
    if (v < servo_min_deg[i] || v > servo_max_deg[i])
    {
      Reply("ERR joint range\r\n");
      return;
    }
    target[i] = (uint8_t)lroundf(v);
    StartMove(target,(uint8_t)(1U << i),received);
    return;
  }

  /* Preserve the original USART2 six-angle CSV interface. */
  const char *p = line;
  for (unsigned i = 0; i < SERVO_COUNT; ++i)
  {
    float v;
    if (!Number(&p,&v) || v < servo_min_deg[i] || v > servo_max_deg[i] ||
        (i+1 < SERVO_COUNT ? *p!=',' : *p!='\0'))
    {
      Reply("ERR invalid command or joint range\r\n");
      return;
    }
    target[i] = (uint8_t)lroundf(v);
    if (*p) ++p;
  }
  StartMove(target,(1U<<SERVO_COUNT)-1U,received);
}

/* Only the ISR writes the unfinished slot. Bad bytes invalidate the entire
 * line, so a broken decimal command cannot become a different valid one. */
static void ReceiveByte(Receiver *rx, uint8_t ch, uint8_t capacity)
{
  uint32_t now = HAL_GetTick();
  Frame *frame = &rx->slots[rx->head];
  if (rx->length && (uint32_t)(now - rx->last_byte) >= FRAME_TIMEOUT_MS)
    rx->discard = 1U;
  rx->last_byte = now;
  if (ch == '\r' || ch == '\n')
  {
    uint8_t next = (rx->head + 1U) % RX_SLOTS;
    if (rx->discard || (rx->length && next == rx->tail))
      rx->fault = 1U;
    else if (rx->length)
    {
      frame->data[rx->length] = '\0';
      frame->received = now;
      rx->head = next;
    }
    rx->length = rx->discard = 0U;
  }
  else if (ch < 32U || ch > 126U || rx->length >= capacity - 1U)
    rx->discard = 1U;
  else if (!rx->discard)
    frame->data[rx->length++] = (char)ch;
}

/* Called only from foreground, with interrupts enabled. */
static void DiscardPending(void)
{
  __disable_irq();
  pc_rx.tail = pc_rx.head;
  if (pc_rx.length) pc_rx.discard = 1U;
  __enable_irq();
}

static uint8_t TakeFrame(Receiver *rx, Frame *out)
{
  if (rx->fault)
  {
    rx->fault = 0U;
    DiscardPending();
    Hold();
    QueueReply(&pc_tx, "ERR UART frame lost; holding\r\n");
    return 0U;
  }
  if (rx->tail == rx->head) return 0U;
  __disable_irq();
  *out = rx->slots[rx->tail];
  rx->tail = (rx->tail + 1U) % RX_SLOTS;
  __enable_irq();
  if ((uint32_t)(HAL_GetTick() - out->received) >= FRAME_TIMEOUT_MS)
  {
    DiscardPending();
    Hold();
    QueueReply(&pc_tx, "ERR stale command; holding\r\n");
    return 0U;
  }
  return 1U;
}

static void Serial_ProcessRx(void)
{
  Frame frame;
  for (uint8_t n=0; n<RX_SLOTS && TakeFrame(&pc_rx,&frame); ++n)
    ProcessCommand(frame.data,frame.received);
}

static void RestartRx(void)
{
  if (HAL_UART_Receive_IT(&huart2, &serial_rx_byte, 1U) != HAL_OK)
    pc_rx.fault = 1U;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
  if (uart != &huart2 || uart->ErrorCode != HAL_UART_ERROR_NONE) return;
  ReceiveByte(&pc_rx, serial_rx_byte, SERIAL_LINE_SIZE);
  RestartRx();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart != &huart2) return;
  pc_rx.fault = pc_rx.discard = 1U;
  if (uart->RxState == HAL_UART_STATE_READY) RestartRx();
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
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* No PWM at boot. Only a valid motion command enables the selected joints. */
  if (HAL_UART_Receive_IT(&huart2, &serial_rx_byte, 1U) != HAL_OK)
    Error_Handler();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Serial_ProcessRx();
    Servo_Update();
    PumpTx(&pc_tx, &huart2);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 100;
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

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 9999;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 99;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  sConfigOC.Pulse = 1500;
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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 99;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 19999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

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
