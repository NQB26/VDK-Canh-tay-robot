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
constexpr int HAL_UART_STATE_READY=0,HAL_UART_ERROR_NONE=0;
struct UART_HandleTypeDef{int Instance,gState,RxState,ErrorCode;};
UART_HandleTypeDef huart1{USART1,0,0,0},huart2{USART2,0,0,0};
bool pwm[6];
int fail=-1, restarts=0;
int channel(int *timer,int c){return timer==&htim3 ? c : c+4;}
int HAL_TIM_PWM_Start(int *t,int c){
  int i=channel(t,c);
  if(i==fail || pwm[i])return 1;
  pwm[i]=true;return HAL_OK;
}
int HAL_TIM_PWM_Stop(int *t,int c){pwm[channel(t,c)]=false;return HAL_OK;}
#define __HAL_TIM_SET_COMPARE(t,c,v) ((void)(v))
int HAL_UART_Receive_IT(UART_HandleTypeDef*,uint8_t*,int){++restarts;return HAL_OK;}
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
std::string reply;
int HAL_UART_Transmit_IT(UART_HandleTypeDef* h,uint8_t* data,int n){
  assert(h->gState==HAL_UART_STATE_READY);
  h->gState=1;
  reply.append((char*)data,n);
  return HAL_OK;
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
void rx(std::string data,UART_HandleTypeDef *port=&huart1){
  for(unsigned char c:data){
    (port==&huart1?bluetooth_rx_byte:serial_rx_byte)=c;
    HAL_UART_RxCpltCallback(port);
  }
}
void flush(){
  for(int i=0;i<3;++i){
    huart1.gState=HAL_UART_STATE_READY;
    PumpTx(&bt_tx,&huart1);
  }
}
void transfer(unsigned ms, std::string expected){
  clockMs+=ms;
  pumpUart();
  assert(Serial1.bytes==expected);
  rx(Serial1.bytes);
  Serial1.bytes.clear();
  Bluetooth_ProcessRx();
  flush();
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
  // HELP is still transmitting when a STOP arrives. Neither a queued slider
  // nor an already received PC command may restart motion in the same cycle.
  reply.clear();
  rx("J1 150\nHELP\r\n");Bluetooth_ProcessRx();
  PumpTx(&bt_tx,&huart1);assert(huart1.gState!=HAL_UART_STATE_READY);
  rx("99,99,99,99,99,99\n",&huart2);
  rx("STATUS\nSTOP\nJ1 140\n");Bluetooth_ProcessRx();Serial_ProcessRx();
  assert(servo_target_deg[0]==servo_current_deg[0]);
  flush();assert(reply.rfind("OK STOP")>reply.rfind("Joystick:") && reply.find("OK STOP")!=std::string::npos);
  rx("90,90,90,90,90,90\n",&huart2);Serial_ProcessRx();
  assert(servo_target_deg[1]==90);
  rx("J,0,0,100,1\n");Bluetooth_ProcessRx();
  assert(!bluetoothCMD.enable && servo_target_deg[1]==90);
  rx("J,0,0,0,0\nj,0,0,100,1\n");Bluetooth_ProcessRx();
  assert(bluetoothCMD.enable);
  Bluetooth_Update20ms();Bluetooth_Update20ms();
  assert(servo_target_deg[0]>servo_current_deg[0]);
  rx("J,10,0,0,1\n");Bluetooth_ProcessRx();Bluetooth_Update20ms();
  assert(servo_target_deg[0]==servo_current_deg[0]);
  clockMs+=200;Bluetooth_Update20ms();assert(!bluetooth_armed&&!bluetoothCMD.enable);
  rx("J,0,0,0,0\n");Bluetooth_ProcessRx();
  clockMs+=205;rx("J,90,0,0,1\n");Bluetooth_ProcessRx();assert(!bluetoothCMD.enable);
  rx("J,0,0,0,0\nJ,7,-7,8,1\n");Bluetooth_ProcessRx();
  assert(!bluetoothCMD.joy_x&&!bluetoothCMD.joy_y&&bluetoothCMD.joy_turn==8);
  rx("J,99999999999999999,0,0,1\n");Bluetooth_ProcessRx();
  assert(!bluetooth_armed&&!bluetoothCMD.enable);
  rx("J,0,0,0,0\nJ,50,0,0,1\n");clockMs+=210;Bluetooth_ProcessRx();
  assert(!bluetoothCMD.enable);
  rx("J1 170\n");Bluetooth_ProcessRx();
  rx("PING\nPING\nPING\nPING\nPING\n");Bluetooth_ProcessRx();
  assert(servo_target_deg[0]==servo_current_deg[0]);
  int old=restarts;
  HAL_UART_ErrorCallback(&huart1);assert(restarts==old+1);
  rx("70\n");Bluetooth_ProcessRx();assert(!bt_rx.fault);
  rx("J1 110\n");Bluetooth_ProcessRx();clockMs+=20;Servo_Update();
  auto last=servo_current_deg[0];
  rx("OFF 1\n");Bluetooth_ProcessRx();
  assert(!pwm[0] && servo_current_deg[0]==last && last!=90);
  rx("OFF ALL\n");Bluetooth_ProcessRx();
  fail=2;
  rx("90,90,90,90,90,90\n");Bluetooth_ProcessRx();
  for(unsigned i=0;i<6;i++)assert(!pwm[i]&&!servo_enabled[i]);
  fail=-1;
  clockMs=UINT32_MAX-80;
  rx("J,0,0,0,0\n");Bluetooth_ProcessRx();
  clockMs+=100;rx("J,0,30,0,1\n");Bluetooth_ProcessRx();Bluetooth_Update20ms();
  assert(bluetoothCMD.enable);
  clockMs+=200;Bluetooth_Update20ms();assert(!bluetoothCMD.enable);
  // Finite differences on the forward model: pure X/Y should have little
  // cross-axis velocity away from singularities and joint limits.
  auto pos=[](bool y){
    float a=0, result=0;
    for(int i=0;i<3;i++){
      a+=(servoX_angle[i]-90)*DEG_TO_RAD;
      result+=(i==2?LINK3:LINK1)*(y?sinf(a):cosf(a));
    }
    return result;
  };
  for(bool y:{false,true}){
    servoX_angle[0]=120;servoX_angle[1]=60;servoX_angle[2]=65;
    float before=pos(y), cross=pos(!y);
    UpdatePlanarAngles(y?0:0.005f,y?0.005f:0);
    assert(pos(y)-before>0.000075f && fabsf(pos(!y)-cross)<0.000012f);
  }
  servoX_angle[0]=servoX_angle[1]=servoX_angle[2]=90;
  UpdatePlanarAngles(MAX_X_SPEED,0);
  for(float a:servoX_angle)assert(isfinite(a)&&a==90);
  puts("ESP32-C3 -> STM32F411 PASS");
}
'''
bridge = ino[ino.index('std::atomic<bool> connected'):ino.index('void ledWrite')]
code = mock + bridge + ''.join(region(k) for k in ['PD','PV','PFP','0']) + tests
with tempfile.TemporaryDirectory() as d:
    subprocess.run(['g++','-std=c++17','-I',str(esp),'-x','c++','-','-o',d+'/test'],
                   input=code,text=True,check=True)
    subprocess.run([d+'/test'],check=True)
