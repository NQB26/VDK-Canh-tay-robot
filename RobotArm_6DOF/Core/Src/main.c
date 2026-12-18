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
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define SERVO_COUNT             6U
#define SERVO_MIN_PULSE_US      700U
#define SERVO_MAX_PULSE_US      2300U
#define SERVO_UPDATE_PERIOD_MS  20U
#define BLUETOOTH_BAUDRATE      9600 /* ESP32-C3 Serial1, 8N1. */
#define BLUETOOTH_LINE_SIZE        80U
#define SERIAL_LINE_SIZE           128U
#define BT_TIMEOUT_MS              200U
#define BT_PERIOD_MS               20U
#define BT_DEADZONE                8

/* Retained from the joystick/Jacobian source. Length unit: metre. */
#define MAX_SERVO_SPEED_DPS        20.0f
#define DEG_TO_RAD                 0.01745329252f
#define RAD_TO_DEG                 57.29577951f
#define CONTROL_DT                 (BT_PERIOD_MS * 0.001f)
#define LINK1                      0.10f
#define LINK2                      0.10f
#define LINK3                      0.09f
#define DAMPING                    0.02f
#define MAX_X_SPEED                0.015f
#define MAX_Y_SPEED                0.015f
#define MAX_Z_TURN_SPEED_DPS       20.0f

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

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_rx;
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
static uint8_t servo_current_deg[SERVO_COUNT] = {90, 135, 60, 90, 60, 90};
static uint8_t servo_target_deg[SERVO_COUNT] = {90, 135, 60, 90, 60, 90};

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

static Receiver bt_rx, pc_rx;
static Transmitter bt_tx, pc_tx;
static uint8_t bluetooth_rx_byte, serial_rx_byte;
static const uint8_t planar[3] = {SERVO_XY_JOINT_1, SERVO_XY_JOINT_2, SERVO_XY_JOINT_3};

/* Web joystick: J,x,y,turn,enable. */
typedef struct
{
  int8_t joy_x;
  int8_t joy_y;
  int8_t joy_turn;
  uint8_t enable;
  uint32_t last_rx_ms;
} BluetoothCommand;

static BluetoothCommand bluetoothCMD = {0};
static uint8_t bluetooth_armed = 0U;
static uint8_t joystick_control_initialized = 0U;
/* Planar IK state is J2, J3, J5 (not consecutive servo indices). */
static float servoX_angle[3] = {135.0f, 60.0f, 60.0f};
static float base_yaw_angle = 90.0f;
static const float direction[3] = {1.0f, 1.0f, 1.0f};
static const float angle_offset[3] = {0.0f, 0.0f, 0.0f};
static const float angle_min[3] = {45.0f, 45.0f, 45.0f};
static const float angle_max[3] = {135.0f, 135.0f, 135.0f};
static uint32_t last_bt_update_ms = 0U;
static uint32_t servo_last_update = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

static void Bluetooth_Send(const char *message);
static void Bluetooth_ProcessRx(void);
static void DiscardPending(void);
static void Bluetooth_HandleCommand(char *line, uint32_t received);
static void Serial_ProcessRx(void);
static void Servo_Update(void);
static void Servo_WriteAngle(uint8_t index, uint8_t angle);
static uint8_t Servo_Enable(uint8_t index);
static uint8_t Servo_SetAllTargets(const float angles[SERVO_COUNT]);
static void Bluetooth_ParseJoystickCommand(char *data, uint32_t received);
static void Bluetooth_Update20ms(void);
static void UpdatePlanarAngles(float vx, float vy);
static float clampf(float value, float min_value, float max_value);
static void StopJoystickAndHold(void);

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

static void Bluetooth_Send(const char *message)
{
  QueueReply(&bt_tx, message);
}

static void Servo_WriteAngle(uint8_t index, uint8_t angle)
{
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
      StopJoystickAndHold();
      Bluetooth_Send("ERR PWM start failed\r\n");
      return 0U;
    }
    started |= (uint8_t)(1U << i);
  }
  return 1U;
}

static void Servo_Update(void)
{
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - servo_last_update) < SERVO_UPDATE_PERIOD_MS)
    return;
  servo_last_update = now;

  for (uint8_t i = 0; i < SERVO_COUNT; i++)
  {
    if (!servo_enabled[i] || servo_current_deg[i] == servo_target_deg[i])
      continue;

    if (servo_current_deg[i] < servo_target_deg[i])
      servo_current_deg[i]++;
    else
      servo_current_deg[i]--;

    Servo_WriteAngle(i, servo_current_deg[i]);
  }
}

static float clampf(float value, float min_value, float max_value)
{
  if (value < min_value) return min_value;
  if (value > max_value) return max_value;
  return value;
}

/*
 * Damped least squares for the J2/J3/J5 chain.
 * The three links move in one XY plane. servoX_angle contains relative servo
 * angles, with 90 degrees treated as the zero-angle reference.
 */
static void UpdatePlanarAngles(float vx, float vy)
{
  float q[3];
  float t1, t2, t3;
  float sinx1, sinx2, sinx3;
  float cosy1, cosy2, cosy3;
  float JacobianX[3];
  float JacobianY[3];
  float dq[3] = {0.0f, 0.0f, 0.0f};
  uint8_t fixed = 0U;

  for (uint8_t i = 0U; i < 3U; i++)
    q[i] = angle_offset[i] + direction[i] *
           (servoX_angle[i] - 90.0f) * DEG_TO_RAD;

  t1 = q[0];
  t2 = q[0] + q[1];
  t3 = q[0] + q[1] + q[2];

  sinx1 = sinf(t1);
  sinx2 = sinf(t2);
  sinx3 = sinf(t3);
  cosy1 = cosf(t1);
  cosy2 = cosf(t2);
  cosy3 = cosf(t3);

  JacobianX[0] = -LINK1 * sinx1 - LINK2 * sinx2 - LINK3 * sinx3;
  JacobianX[1] =                  - LINK2 * sinx2 - LINK3 * sinx3;
  JacobianX[2] =                                   - LINK3 * sinx3;

  JacobianY[0] = LINK1 * cosy1 + LINK2 * cosy2 + LINK3 * cosy3;
  JacobianY[1] =                 LINK2 * cosy2 + LINK3 * cosy3;
  JacobianY[2] =                                  LINK3 * cosy3;

  /* Solve both rows even when one requested velocity is zero.
   * If a joint is at a stop, re-solve with its outward motion excluded. */
  for (uint8_t pass = 0; pass < 3; ++pass)
  {
    float A = DAMPING * DAMPING, B = 0.0f, C = DAMPING * DAMPING;
    for (uint8_t i = 0; i < 3; ++i)
    {
      if (fixed & (1U << i)) continue;
      A += JacobianX[i] * JacobianX[i];
      B += JacobianX[i] * JacobianY[i];
      C += JacobianY[i] * JacobianY[i];
    }
    float det = A*C - B*B;
    if (det <= 1.0e-8f) return;
    float ux = (C*vx - B*vy) / det;
    float uy = (A*vy - B*vx) / det;
    uint8_t before = fixed;
    for (uint8_t i = 0; i < 3; ++i)
    {
      if (fixed & (1U << i)) continue;
      dq[i] = (JacobianX[i]*ux + JacobianY[i]*uy) * RAD_TO_DEG * direction[i];
      if ((servoX_angle[i] <= angle_min[i] && dq[i] < 0.0f) ||
          (servoX_angle[i] >= angle_max[i] && dq[i] > 0.0f))
      {
        fixed |= (uint8_t)(1U << i);
        dq[i] = 0.0f;
      }
    }
    if (before == fixed) break;
  }

  /* A common speed scale preserves the computed direction. */
  float peak = MAX_SERVO_SPEED_DPS;
  for (uint8_t i = 0; i < 3; ++i)
    if (fabsf(dq[i]) > peak) peak = fabsf(dq[i]);
  for (uint8_t i = 0; i < 3; ++i)
    servoX_angle[i] = clampf(servoX_angle[i] + dq[i] * (MAX_SERVO_SPEED_DPS / peak) * CONTROL_DT,
                              angle_min[i], angle_max[i]);
}

static void StopJoystickAndHold(void)
{
  bluetooth_armed = 0U;
  bluetoothCMD.joy_x = 0;
  bluetoothCMD.joy_y = 0;
  bluetoothCMD.joy_turn = 0;
  bluetoothCMD.enable = 0U;

  for (uint8_t i = 0U; i < SERVO_COUNT; i++)
    servo_target_deg[i] = servo_current_deg[i];

  joystick_control_initialized = 0U;
}

static uint8_t JoystickExpired(uint32_t now)
{
  if (!bluetooth_armed || (uint32_t)(now - bluetoothCMD.last_rx_ms) < BT_TIMEOUT_MS)
    return 0U;
  uint8_t moving = bluetoothCMD.enable;
  StopJoystickAndHold();
  if (moving) Bluetooth_Send("ERR joystick timeout; release and retry\r\n");
  return 1U;
}

/* Bound the magnitude during parsing, before a long number can overflow. */
static uint8_t ParseAxis(const char **cursor, int8_t *axis)
{
  const char *p = *cursor;
  int sign = 1, v = 0;
  if (*p == '-' || *p == '+') sign = (*p++ == '-') ? -1 : 1;
  if (*p < '0' || *p > '9') return 0U;
  do {
    v = 10*v + (*p++ - '0');
    if (v > 100) return 0U;
  } while (*p >= '0' && *p <= '9');
  if (*p++ != ',') return 0U;
  *cursor = p;
  *axis = (int8_t)((v < BT_DEADZONE) ? 0 : sign*v);
  return 1U;
}

static void Bluetooth_ParseJoystickCommand(char *data, uint32_t received)
{
  const char *p = data + 2;
  int8_t x, y, turn;
  if (!ParseAxis(&p, &x) || !ParseAxis(&p, &y) || !ParseAxis(&p, &turn) ||
      (*p != '0' && *p != '1') || p[1] != '\0')
  {
    StopJoystickAndHold();
    Bluetooth_Send("ERR joystick format/range\r\n");
    return;
  }
  if ((uint32_t)(HAL_GetTick() - received) >= BT_TIMEOUT_MS)
  {
    StopJoystickAndHold();
    return;
  }
  if (*p == '0')
  {
    StopJoystickAndHold();
    bluetooth_armed = (uint8_t)(!x && !y && !turn);
  }
  else
  {
    JoystickExpired(received);
    if (!bluetooth_armed) return;
    bluetoothCMD.enable = 1U;
    bluetoothCMD.joy_x = x;
    bluetoothCMD.joy_y = y;
    bluetoothCMD.joy_turn = turn;
  }
  bluetoothCMD.last_rx_ms = received;
}

static void Bluetooth_Update20ms(void)
{
  if (JoystickExpired(HAL_GetTick()) || !bluetoothCMD.enable) return;
  uint8_t need_xy = (bluetoothCMD.joy_x || bluetoothCMD.joy_y);
  uint8_t need_yaw = (bluetoothCMD.joy_turn != 0);
  uint8_t mask = need_yaw ? (1U << SERVO_BASE_YAW) : 0U;

  if (need_xy)
  {
    for (uint8_t k = 0; k < 3; ++k)
    {
      uint8_t i = planar[k];
      if (servo_current_deg[i] < angle_min[k] || servo_current_deg[i] > angle_max[k])
      {
        StopJoystickAndHold();
        Bluetooth_Send("ERR set J2/J3/J5 within 45..135 deg before XY motion\r\n");
        return;
      }
      mask |= (uint8_t)(1U << i);
    }
  }
  if (!EnableGroup(mask)) return;

  /* Releasing one pad must not stop the other or leave a pending step. */
  if (!joystick_control_initialized || !need_xy)
    for (uint8_t k = 0; k < 3; ++k)
      servoX_angle[k] = (float)servo_current_deg[planar[k]];
  if (!joystick_control_initialized || !need_yaw)
    base_yaw_angle = (float)servo_current_deg[SERVO_BASE_YAW];
  joystick_control_initialized = 1U;

  if (need_xy)
    UpdatePlanarAngles(bluetoothCMD.joy_x * (MAX_X_SPEED / 100.0f),
                       bluetoothCMD.joy_y * (MAX_Y_SPEED / 100.0f));
  for (uint8_t k = 0; k < 3; ++k)
    servo_target_deg[planar[k]] = (uint8_t)lroundf(servoX_angle[k]);

  float rate = bluetoothCMD.joy_turn * (MAX_Z_TURN_SPEED_DPS / 100.0f);
  base_yaw_angle = clampf(base_yaw_angle + rate * CONTROL_DT,
                          servo_min_deg[SERVO_BASE_YAW], servo_max_deg[SERVO_BASE_YAW]);
  servo_target_deg[SERVO_BASE_YAW] = (uint8_t)lroundf(base_yaw_angle);
}

/* Validate the complete pose before enabling any channel. */
static uint8_t Servo_SetAllTargets(const float angles[SERVO_COUNT])
{
  uint8_t new_targets[SERVO_COUNT];

  for (uint8_t i = 0U; i < SERVO_COUNT; i++)
  {
    if (!isfinite(angles[i]) ||
        angles[i] < (float)servo_min_deg[i] ||
        angles[i] > (float)servo_max_deg[i])
      return 0U;
    new_targets[i] = (uint8_t)lroundf(angles[i]);
  }

  if (!EnableGroup((1U << SERVO_COUNT) - 1U)) return 0U;
  StopJoystickAndHold();
  for (uint8_t i = 0U; i < SERVO_COUNT; i++)
    servo_target_deg[i] = new_targets[i];

  return 1U;
}

static char *SkipSpaces(char *s)
{
  while (*s == ' ' || *s == '\t')
    s++;
  return s;
}

static uint8_t IsEnd(const char *s)
{
  return *s == '\0';
}

static void Bluetooth_HandleCommand(char *line, uint32_t received)
{
  char reply[96];
  char *p = SkipSpaces(line);
  size_t len = strlen(p);

  while (len > 0U && (p[len - 1U] == ' ' || p[len - 1U] == '\t'))
    p[--len] = '\0';
  if (len == 0U)
    return;

  /* Joystick stream: J,x,y,turn,enable. Do not ACK every high-rate packet. */
  if ((p[0] == 'J' || p[0] == 'j') && p[1] == ',')
  {
    Bluetooth_ParseJoystickCommand(p, received);
    return;
  }

  if (strcmp(p, "HELP") == 0 || strcmp(p, "help") == 0)
  {
    Bluetooth_Send("Joystick: J,x,y,turn,enable (-100..100)\r\n");
    Bluetooth_Send("Release first: J,0,0,0,0 then enable=1\r\n");
    Bluetooth_Send("XY=planar Jacobian on J2/J3/J5; turn=J1 base yaw\r\n");
    Bluetooth_Send("J4 controls wrist; J6 controls gripper\r\n");
    Bluetooth_Send("J1 90 / J1 +10 / J1 -10 : single joint\r\n");
    Bluetooth_Send("STATUS | STOP | OFF 1 | OFF ALL | PING\r\n");
    Bluetooth_Send("CSV: 6 angles on BLE/USART1 or USART2 (115200)\r\n");
    return;
  }

  if (strcmp(p, "PING") == 0 || strcmp(p, "ping") == 0)
  {
    Bluetooth_Send("PONG\r\n");
    return;
  }

  if (strcmp(p, "STOP") == 0 || strcmp(p, "stop") == 0)
  {
    DiscardPending();
    StopJoystickAndHold();
    Bluetooth_Send("OK STOP (holding current position)\r\n");
    return;
  }

  if (strcmp(p, "STATUS") == 0 || strcmp(p, "status") == 0)
  {
    for (uint8_t i = 0U; i < SERVO_COUNT; i++)
    {
      snprintf(reply, sizeof(reply), "J%u: %u -> %u, %s\r\n",
               (unsigned)(i + 1U), (unsigned)servo_current_deg[i],
               (unsigned)servo_target_deg[i], servo_enabled[i] ? "ON" : "OFF");
      Bluetooth_Send(reply);
    }
    return;
  }

  if (strncmp(p, "OFF ", 4U) == 0 || strncmp(p, "off ", 4U) == 0)
  {
    char *arg = SkipSpaces(p + 4);
    uint8_t all = (strcmp(arg, "ALL") == 0 || strcmp(arg, "all") == 0);
    if (!all && !(arg[0] >= '1' && arg[0] <= '6' && arg[1] == '\0'))
    {
      Bluetooth_Send("ERR use OFF 1..6 or OFF ALL\r\n");
      return;
    }
    DiscardPending();
    StopJoystickAndHold();
    /* OFF cannot physically return a joint to 90 degrees. Preserve its last
     * command as the starting point for the next enable. */
    uint8_t failed = 0U;
    for (uint8_t i = 0U; i < SERVO_COUNT; ++i)
    {
      if (!servo_enabled[i] || (!all && i != (uint8_t)(arg[0] - '1'))) continue;
      if (HAL_TIM_PWM_Stop(servo_timers[i], servo_channels[i]) == HAL_OK)
        servo_enabled[i] = 0U;
      else
        failed = 1U;
    }
    if (failed)
      Bluetooth_Send("ERR PWM stop failed; check STATUS\r\n");
    else if (all)
      Bluetooth_Send("OK OFF ALL (no holding torque)\r\n");
    else
    {
      snprintf(reply, sizeof(reply), "OK J%c OFF (no holding torque)\r\n", arg[0]);
      Bluetooth_Send(reply);
    }
    return;
  }

  /* Optional six-angle CSV command over Bluetooth as well as USART2. */
  {
    float angles[SERVO_COUNT];
    int used = 0;
    if (sscanf(p, "%f,%f,%f,%f,%f,%f %n",
               &angles[0], &angles[1], &angles[2],
               &angles[3], &angles[4], &angles[5], &used) == 6 &&
        used > 0 && p[used] == '\0')
    {
      if (Servo_SetAllTargets(angles))
        Bluetooth_Send("OK six joint targets accepted\r\n");
      else
        Bluetooth_Send("ERR six-angle command rejected\r\n");
      return;
    }
  }

  /* A direct joint command overrides joystick and CSV motion. */
  if ((p[0] == 'J' || p[0] == 'j') &&
      p[1] >= '1' && p[1] <= '6' &&
      (p[2] == ' ' || p[2] == '\t'))
  {
    uint8_t i = (uint8_t)(p[1] - '1');
    char *value_text = SkipSpaces(p + 3);
    int sign = 1;
    uint8_t relative = 0U;

    if (*value_text == '+' || *value_text == '-')
    {
      relative = 1U;
      if (*value_text == '-') sign = -1;
      value_text++;
    }
    if (*value_text < '0' || *value_text > '9')
    {
      Bluetooth_Send("ERR missing angle\r\n");
      return;
    }

    int value = 0;
    while (*value_text >= '0' && *value_text <= '9')
    {
      value = value * 10 + (*value_text++ - '0');
      if (value > 180)
      {
        Bluetooth_Send("ERR angle magnitude must be 0..180\r\n");
        return;
      }
    }
    if (!IsEnd(SkipSpaces(value_text)))
    {
      Bluetooth_Send("ERR invalid angle text\r\n");
      return;
    }

    int target = relative ? (int)servo_target_deg[i] + sign * value : value;
    if (target < (int)servo_min_deg[i] || target > (int)servo_max_deg[i])
    {
      snprintf(reply, sizeof(reply), "ERR J%u allowed range %u..%u deg\r\n",
               (unsigned)(i + 1U), (unsigned)servo_min_deg[i],
               (unsigned)servo_max_deg[i]);
      Bluetooth_Send(reply);
      return;
    }

    StopJoystickAndHold();
    if (!Servo_Enable(i))
    {
      Bluetooth_Send("ERR PWM start failed\r\n");
      return;
    }
    servo_target_deg[i] = (uint8_t)target;

    snprintf(reply, sizeof(reply), "OK J%u target=%u deg\r\n",
             (unsigned)(i + 1U), (unsigned)target);
    Bluetooth_Send(reply);
    return;
  }

  Bluetooth_Send("ERR unknown command; send HELP\r\n");
}

/* Only the ISR writes the unfinished slot. Bad bytes invalidate the entire
 * line, so a broken decimal command cannot become a different valid one. */
static void ReceiveByte(Receiver *rx, uint8_t ch, uint8_t capacity)
{
  uint32_t now = HAL_GetTick();
  Frame *frame = &rx->slots[rx->head];
  if (rx->length && (uint32_t)(now - rx->last_byte) >= BT_TIMEOUT_MS)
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
  bt_rx.tail = bt_rx.head;
  pc_rx.tail = pc_rx.head;
  if (bt_rx.length) bt_rx.discard = 1U;
  if (pc_rx.length) pc_rx.discard = 1U;
  __enable_irq();
}

static uint8_t TakeFrame(Receiver *rx, Frame *out)
{
  if (rx->fault)
  {
    rx->fault = 0U;
    DiscardPending();
    StopJoystickAndHold();
    QueueReply(rx == &bt_rx ? &bt_tx : &pc_tx, "ERR UART frame lost; holding\r\n");
    return 0U;
  }
  if (rx->tail == rx->head) return 0U;
  __disable_irq();
  *out = rx->slots[rx->tail];
  rx->tail = (rx->tail + 1U) % RX_SLOTS;
  __enable_irq();
  if ((uint32_t)(HAL_GetTick() - out->received) >= BT_TIMEOUT_MS)
  {
    DiscardPending();
    StopJoystickAndHold();
    QueueReply(rx == &bt_rx ? &bt_tx : &pc_tx, "ERR stale command; holding\r\n");
    return 0U;
  }
  return 1U;
}

static void Bluetooth_ProcessRx(void)
{
  Frame frame;
  for (uint8_t n = 0; n < RX_SLOTS && TakeFrame(&bt_rx, &frame); ++n)
    Bluetooth_HandleCommand(frame.data, frame.received);
}

static void Serial_ProcessRx(void)
{
  Frame frame;
  float angles[SERVO_COUNT];
  int used = 0;
  if (!TakeFrame(&pc_rx, &frame)) return;
  if (sscanf(frame.data, "%f,%f,%f,%f,%f,%f %n",
             &angles[0], &angles[1], &angles[2],
             &angles[3], &angles[4], &angles[5], &used) == 6 &&
      used > 0 && frame.data[used] == '\0' && Servo_SetAllTargets(angles))
    QueueReply(&pc_tx, "OK six targets accepted\r\n");
  else
    QueueReply(&pc_tx, "ERR six-angle command rejected\r\n");
}

static void RestartRx(UART_HandleTypeDef *uart)
{
  uint8_t *byte = uart == &huart1 ? &bluetooth_rx_byte : &serial_rx_byte;
  if (HAL_UART_Receive_IT(uart, byte, 1U) != HAL_OK)
    (uart == &huart1 ? &bt_rx : &pc_rx)->fault = 1U;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
  if (uart != &huart1 && uart != &huart2) return;
  if (uart->ErrorCode != HAL_UART_ERROR_NONE)
    return; /* HAL_UART_IRQHandler invokes the error callback next. */
  if (uart == &huart1)
    ReceiveByte(&bt_rx, bluetooth_rx_byte, BLUETOOTH_LINE_SIZE);
  else
    ReceiveByte(&pc_rx, serial_rx_byte, SERIAL_LINE_SIZE);
  RestartRx(uart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart != &huart1 && uart != &huart2) return;
  Receiver *rx = uart == &huart1 ? &bt_rx : &pc_rx;
  rx->fault = rx->discard = 1U;
  if (uart->RxState == HAL_UART_STATE_READY) RestartRx(uart);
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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* Do not start PWM at boot; enable each output when its first command arrives. */
  servo_last_update = HAL_GetTick();
  last_bt_update_ms = servo_last_update;

  if (HAL_UART_Receive_IT(&huart1, &bluetooth_rx_byte, 1U) != HAL_OK)
    Error_Handler();
  if (HAL_UART_Receive_IT(&huart2, &serial_rx_byte, 1U) != HAL_OK)
    Error_Handler();

  Bluetooth_Send("RobotArm ready. ESP32-C3 joystick J,x,y,turn,enable; HELP for details\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    Bluetooth_ProcessRx();
    Serial_ProcessRx();

    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_bt_update_ms) >= BT_PERIOD_MS)
    {
      last_bt_update_ms = now;
      Bluetooth_Update20ms();
    }

    Servo_Update();
    PumpTx(&bt_tx, &huart1);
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
  huart1.Init.BaudRate = BLUETOOTH_BAUDRATE;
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
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);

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
