"""Build the STM32 user code for the host and drive it via an Ubuntu PTY."""
from pathlib import Path
import os
import pty
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
stm = (root / 'RobotArm_6DOF/Core/Src/main.c').read_text()


def region(name):
    return stm.split('/* USER CODE BEGIN '+name+' */')[1].split('/* USER CODE END '+name+' */')[0]


mock = r'''
#include <assert.h>
#include <poll.h>
#include <time.h>
#include <unistd.h>
#include <stdint.h>
#include "xy_kinematics.h"

static uint32_t ticks;
static uint32_t HAL_GetTick(void) {return ticks;}
enum {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4};
enum {HAL_OK=0, HAL_UART_ERROR_NONE=0, HAL_UART_STATE_READY=0};
typedef int TIM_HandleTypeDef;
static TIM_HandleTypeDef htim3, htim4;
typedef struct {int gState, RxState, ErrorCode;} UART_HandleTypeDef;
static UART_HandleTypeDef huart2;
static int fd=-1, failed=-1;
static char output[8192];
static uint32_t mock_pulse[6];
static int channel(TIM_HandleTypeDef *timer,int c){return (timer==&htim3?0:4)+c;}
#define __HAL_TIM_SET_COMPARE(t,c,v) (mock_pulse[channel(t,c)]=(v))
#define HAL_TIM_PWM_Start(t,c) (failed==channel(t,c))
#define HAL_TIM_PWM_Stop(t,c) HAL_OK
#define HAL_UART_Receive_IT(...) HAL_OK
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
static int HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,uint8_t *data,int n){
  (void)uart;
  if(fd>=0) assert(write(fd,data,n)==n);
  else strncat(output,(char*)data,n);
  return HAL_OK;
}
'''

tests = r'''
static void loop(void){
  Serial_ProcessRx();
  Servo_Update();
  PumpTx(&pc_tx,&huart2);
}
static void receive(char c){
  serial_rx_byte=c;
  HAL_UART_RxCpltCallback(&huart2);
}
static void feed(const char *text){
  while (*text) receive(*text++);
  loop(); loop();
}
static void test_mounting(void){
  for(int i=0;i<6;i++){
    uint32_t previous=0;
    for(int angle=0;angle<=180;angle++){
      Servo_WriteAngle(i,angle);
      uint32_t pulse=mock_pulse[i];
      if(angle==0) assert(pulse==(i==2 ? 2300U : 700U));
      if(angle==90) assert(pulse==1500);
      if(angle==180) assert(pulse==(i==2 ? 700U : 2300U));
      if(angle>0) assert(i==2 ? pulse<previous : pulse>previous);
      previous=pulse;
    }
  }
  feed("J3 -1\n");
  assert(servo_current_deg[2]==120 && mock_pulse[2]==1233);
  ticks+=50;loop();
  assert(servo_current_deg[2]==119 && mock_pulse[2]==1242);
  feed("STATUS\n");
  assert(strstr(output,"J=90,135,119,90,60,90"));
  feed("J3 120\n");ticks+=50;loop();
  assert(servo_current_deg[2]==120 && mock_pulse[2]==1233);
  feed("OFF 3\n");
  output[0]=0;
  puts("PASS: only J3 mirrored, initial PWM preserved, relative/absolute angles and STATUS");
}
static void finish_move(void){
  for(int n=0;n<180 && motion.steps;n++){ticks+=50;feed("KEEP\n");}
  assert(!motion.steps);
}
static void test_joint_limits(void){
  feed("0,0,0,0,0,45\n");
  finish_move();
  for(int i=0;i<5;i++)assert(servo_current_deg[i]==0);
  assert(servo_current_deg[5]==45);
  feed("J2 -1\nJ6 44\n");
  assert(!motion.steps);
  feed("180,180,180,180,180,135\n");
  finish_move();
  for(int i=0;i<5;i++)assert(servo_current_deg[i]==180);
  assert(servo_current_deg[5]==135 && mock_pulse[2]==700);
  feed("J3 +1\nJ6 136\n");
  assert(!motion.steps);

  /* Start outside the old XY limits and reach a point requiring J2 < 45. */
  feed("XY 0 -290\n");
  assert(motion.steps);
  finish_move();
  Point p=ForwardXY(servo_current_deg[1],servo_current_deg[2],servo_current_deg[4]);
  assert(servo_current_deg[1]<45 && hypotf(p.x,p.y+290)<=XY_TOL_MM);
  assert(servo_current_deg[0]==180 && servo_current_deg[3]==180 && servo_current_deg[5]==135);
  puts("PASS: J1-J5 0..180, J6 45..135, XY from full-range joint positions");
}
static void test(void){
  test_mounting();
  for(int i=0;i<6;i++)assert(!servo_enabled[i]);
  feed("XY 0 0\n");
  assert(strstr(output,"ERR unreachable"));
  feed("XY 291 0\nXY nan 50\nXY 255 70abc\n");
  for(int i=0;i<6;i++)assert(!servo_enabled[i]);
  failed=4;
  feed("XY 255 70\n");
  for(int i=0;i<6;i++)assert(!servo_enabled[i]);
  failed=-1;
  feed("XY 255 ");
  assert(!motion.steps);
  feed("70\r\n");
  for(int i=0;i<6;i++)assert(servo_enabled[i]==(i==1 || i==2 || i==4));
  for(int n=0;n<100 && motion.steps;n++){
    ticks+=50;feed("KEEP\n");
  }
  assert(!motion.steps && strstr(output,"DONE"));
  Point actual=ForwardXY(servo_current_deg[1],servo_current_deg[2],servo_current_deg[4]);
  assert(hypotf(actual.x-255,actual.y-70)<=XY_TOL_MM);
  assert(mock_pulse[1]>=1100 && mock_pulse[1]<=1900);
  assert(mock_pulse[2]==(uint32_t)lroundf(2300.0f-servo_current_deg[2]*1600.0f/180.0f));
  feed("XY 290 0\n");assert(motion.steps);
  ticks+=50;loop();feed("STOP\nJ1 110\n");
  assert(!motion.steps && !servo_enabled[0]);
  ticks=UINT32_MAX-100;
  feed("XY 290 0\n");assert(motion.steps);
  ticks+=500;feed("KEEP\n");assert(!motion.steps && strstr(output,"timeout"));
  feed("J6 136\n");assert(!servo_enabled[5]);
  feed("J6 +5\n");ticks+=50;loop();
  assert(servo_current_deg[5]==91);
  feed("OFF ALL\n");assert(!motion.steps);
  for(int i=0;i<6;i++)assert(!servo_enabled[i]);
  feed("90,135,60,90,60,90\n");
  for(int i=0;i<6;i++)assert(servo_enabled[i]);
  finish_move();
  assert(servo_current_deg[2]==60 && mock_pulse[2]==1767);
  assert(mock_pulse[1]==1900 && mock_pulse[4]==1233);
  test_joint_limits();
  uint8_t start[3]={135,120,60}, dest[3];
  for(int a=0;a<=180;a+=15)for(int b=0;b<=180;b+=15)for(int c=0;c<=180;c+=15){
    Point goal=ForwardXY(a,b,c);
    if (!SolveXY(goal,start,dest)) {fprintf(stderr, "Failed %d %d %d at %.8f %.8f r2 %.8f\n",a,b,c,goal.x,goal.y,goal.x*goal.x+goal.y*goal.y); abort();}
    Point p=ForwardXY(dest[0],dest[1],dest[2]);
    assert(hypotf(p.x-goal.x,p.y-goal.y)<=XY_TOL_MM+0.001f);
    for(int k=0;k<3;k++)assert(dest[k]<=180);
  }
  puts("PASS: 2197 FK/IK poses, parser, PWM, STOP, KEEP timeout and rollover");
}
int main(int argc,char **argv){
  if(argc==1){test();return 0;}
  fd=atoi(argv[1]);
  struct pollfd port={fd,POLLIN,0};
  for(;;){
    int n=poll(&port,1,2);
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC,&ts);
    ticks=(uint32_t)(ts.tv_sec*1000UL+ts.tv_nsec/1000000);
    if(n>0 && (port.revents&POLLIN)){
      char c;
      if(read(fd,&c,1)==1)receive(c);
    }
    loop();
  }
}
'''


def integration(binary):
    master, slave = pty.openpty()
    sim = subprocess.Popen([binary, str(master)], pass_fds=(master,))
    try:
        cli = [sys.executable, str(root/'laptop/robot_xy.py'), '--port', os.ttyname(slave)]
        result = subprocess.run(cli, input='255 70\n260,40\n0 0\nSTATUS\nq\n',
                                capture_output=True, text=True, timeout=15)
        print(result.stdout)
        assert result.returncode == 0, result.stderr
        assert result.stdout.count('DONE X=') == 2
        assert 'PWM=0x16' in result.stdout and 'ERR unreachable' in result.stdout
        assert 'OK STOP' in result.stdout
        one = subprocess.run(cli+['--xy','260','-40'],capture_output=True,text=True,timeout=15)
        assert one.returncode == 0 and 'DONE X=' in one.stdout, (one.stdout,one.stderr)
        # This move takes over 500 ms. It can only finish with regular KEEP frames.
        long_move = subprocess.run(cli+['--xy','290','0'], capture_output=True,
                                   text=True, timeout=15)
        assert long_move.returncode == 0 and 'DONE X=' in long_move.stdout, (
            long_move.stdout, long_move.stderr)
        print("PASS: laptop CLI <-> PTY <-> STM32 user code")
    finally:
        sim.terminate()
        sim.wait()
        os.close(slave)
        os.close(master)


with tempfile.TemporaryDirectory() as tmp:
    binary = str(Path(tmp)/'sim')
    source = region('Includes')+mock+''.join(region(r) for r in ['PD','PV','PFP','0'])+tests
    subprocess.run(['gcc','-std=gnu11','-Wall','-Werror','-I',str(root/'RobotArm_6DOF/Core/Inc'),
                    '-x','c','-','-lm','-o',binary],input=source,text=True,check=True)
    subprocess.run([binary],check=True)
    integration(binary)
