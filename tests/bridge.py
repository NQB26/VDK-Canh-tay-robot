"""Compile the actual ESP command path and STM32 user functions with host I/O stubs."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
esp = root/'esp32c3_ble_code'
ino = (esp/'esp32c3_ble_code.ino').read_text()
stm = (root/'RobotArm_6DOF/Core/Src/main.c').read_text()

def region(name):
    return stm.split('/* USER CODE BEGIN '+name+' */')[1].split('/* USER CODE END '+name+' */')[0]

mock = r'''
#include <atomic>
#include <cassert>
#include <deque>
#include <math.h>
#include <stdio.h>
#include <string>
#include "CommandLine.h"

uint32_t clockMs = 0;
uint32_t millis(){return clockMs;}
uint32_t HAL_GetTick(){return clockMs;}
enum {TIM_CHANNEL_1,TIM_CHANNEL_2,TIM_CHANNEL_3,TIM_CHANNEL_4,USART1,USART2};
constexpr int HAL_OK=0, pdTRUE=1;
using TIM_HandleTypeDef = int;
int htim3,htim4;
struct UART_HandleTypeDef{int Instance;} huart1{USART1},huart2{USART2};
#define HAL_TIM_PWM_Start(t,c) HAL_OK
#define HAL_TIM_PWM_Stop(t,c) ((void)0)
#define __HAL_TIM_SET_COMPARE(t,c,v) ((void)(v))
#define HAL_UART_Receive_IT(...) ((void)0)
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
std::string reply;
void HAL_UART_Transmit(UART_HandleTypeDef*, uint8_t* data,int n,int){
  reply.append((char*)data,n);
}
struct UART {
  std::string bytes;
  void print(const char* text){bytes+=text;}
  void write(char c){bytes+=c;}
} Serial1;
using QueueHandle_t = int;
std::deque<Command> fifo;
void xQueueReset(int){fifo.clear();}
int xQueueSend(int,const Command *c,int){
  if(fifo.size()==4) return 0;
  fifo.push_back(*c); return 1;
}
int xQueueReceive(int, Command *c,int){
  if(fifo.empty()) return 0;
  *c=fifo.front();fifo.pop_front();return 1;
}
'''
tests = r'''
void ble(std::string text){
  parser.receive((const uint8_t*)text.data(), text.size(), millis(), enqueueCommand);
}
void transfer(unsigned ms, std::string expected){
  clockMs+=ms;
  pumpUart();
  assert(Serial1.bytes==expected);
  for(char c:Serial1.bytes){
    bluetooth_rx_byte=c;
    HAL_UART_RxCpltCallback(&huart1);
  }
  Serial1.bytes.clear();
  Bluetooth_ProcessRx();
}
int main(){
  connected=true;
  ble("ping\r\n");transfer(0,"PING\n");assert(reply=="PONG\r\n");
  ble("J,0,0,0,0\n");transfer(100,"J,0,0,0,0\n");assert(bluetooth_armed);
  ble("J,40,-10,50,1\n");transfer(50,"J,40,-10,50,1\n");
  Bluetooth_Update20ms();
  assert(bluetoothCMD.enable && servo_enabled[0] && servo_enabled[1] &&
         servo_enabled[2] && servo_enabled[4] && !servo_enabled[3] && !servo_enabled[5]);
  ble("J,1,0,0,1\nJ,0,0,0,0\n");transfer(50,"J,0,0,0,0\n");
  assert(!bluetoothCMD.enable);
  ble("120,120,120,120,120,");transfer(40,"");
  ble("120\n");transfer(10,"120,120,120,120,120,120\n");
  for(auto x:servo_target_deg)assert(x==120);
  ble("J4 -5\n");transfer(100,"J4 -5\n");assert(servo_target_deg[3]==115);
  ble("J6 140\n");transfer(100,"J6 140\n");assert(servo_target_deg[5]!=140);
  ble("STATUS\n");transfer(100,"STATUS\n");
  ble("J1 160\n");ble("STOP\n");transfer(20,"STOP\n");transfer(200,"STOP\n");
  assert(servo_target_deg[0]==servo_current_deg[0] && !bluetooth_armed);
  ble("J1 17");ble("STOP\n");transfer(100,"STOP\n");
  ble(std::string(80,'1')+"\n");transfer(100,"STOP\n");
  ble("J1 1");transfer(500,"");ble("80\n");transfer(1,"STOP\n");
  ble("J2 50\n");connected=false;parser.reset();requestStop();transfer(100,"STOP\n");
  connected=true;transfer(100,"");
  puts("ESP32-C3 -> STM32F411 PASS");
}
'''
bridge = ino[ino.index('std::atomic<bool> connected'):ino.index('void ledWrite')]
code = mock + bridge + ''.join(region(k) for k in ['PD','PV','PFP','0']) + tests
with tempfile.TemporaryDirectory() as d:
    subprocess.run(['g++','-std=c++17','-I',str(esp),'-x','c++','-','-o',d+'/test'],
                   input=code,text=True,check=True)
    subprocess.run([d+'/test'],check=True)
