from pathlib import Path
import subprocess,tempfile
src=(Path(__file__).parent.parent/'RobotArm_6DOF/Core/Src/main.c').read_text()
def region(name):
    return src.split('/* USER CODE BEGIN '+name+' */')[1].split('/* USER CODE END '+name+' */')[0]
mock=r'''
#include <stdint.h>
#include <assert.h>
#include <string.h>
#include <stdio.h>
typedef int TIM_HandleTypeDef;
static int htim3,htim4;
enum {TIM_CHANNEL_1,TIM_CHANNEL_2,TIM_CHANNEL_3,TIM_CHANNEL_4,HAL_OK=0};
static struct {int DR;} uart;
static struct {typeof(uart)*Instance;} huart1={&uart};
static uint32_t mock_clock,cc[8],active[8];
#define HAL_GetTick() mock_clock
#define __HAL_UART_GET_FLAG(a,b) 1
#define SLOT(t,c) (((t)==&htim3?0:4)+(c))
#define __HAL_TIM_SET_COMPARE(t,c,p) (cc[SLOT(t,c)]=(p))
#define HAL_TIM_PWM_Start(t,c) (active[SLOT(t,c)]++)
#define HAL_TIM_PWM_Stop(t,c) (active[SLOT(t,c)]=0)
static const char *input;
static int receive(uint8_t *ch){if(!*input)return 1;*ch=*input++;return 0;}
#define HAL_UART_Receive(a,b,c,d) receive(b)
'''
tests=r'''
static void cmd(const char *s){
 input=s;
 while(*input) Bluetooth_ProcessRx();
 input="\n";Bluetooth_ProcessRx();
 while(tx_tail!=tx_head) Bluetooth_PumpTx();
}
static void tick(unsigned ms){
 while(ms--){mock_clock++;Servo_Update();Auto_Update();}
}
int main(void){
 assert(!active[0]);
 cmd("RUN");cmd("DEMO");cmd("SAVE");assert(!saved && !phase && !active[0]);
 cmd("J1 90");assert(active[0]==1 && cc[0]==1500);
 cmd("DEMO");tick(120);assert(cc[0]==1556 && phase==HOLDING_ARM);
 cmd("J2 90");cmd("SAVE");assert(!active[1] && !saved);
 tick(800);assert(cc[0]==1444);
 tick(1500);assert(!phase && cc[0]==1500);
 cmd("DEMO");tick(50);cmd("STOP");unsigned a=cc[0];tick(3000);
 assert(!phase && a==cc[0] && active[0]);
 cmd("J1 90");tick(300);cmd("SAVE");
 cmd("J2 90");cmd("J2 95");cmd("SAVE");assert(saved==1);
 tick(500);cmd("J1 95");tick(500);cmd("SAVE");assert(saved==2);
 cmd("J2 90");tick(500);cmd("RUN");tick(200);
 assert(cc[0]==1500 && cc[1]==1500);
 tick(560);assert(cc[0]>1500 && cc[1]==1500);
 tick(2000);assert(!phase && cc[0]==1556 && cc[1]==1556);
 cmd("RUN");tick(50);cmd("OFF 2");tick(3000);assert(!phase&&!active[1]);
 cmd("RUN");assert(!phase);
 cmd("CLEAR");assert(!saved);
 for(int i=0;i<17;i++)cmd("SAVE");
 assert(saved==16);
 cmd("J1 90");tick(500);mock_clock=UINT32_MAX-300;cmd("DEMO");tick(3000);
 assert(!phase&&cc[0]==1500);
 cmd("DEMO");tick(200);cmd("OFF ALL");tick(2500);assert(!phase&&!active[0]);
 puts("PASS");
}
'''
assert 'HAL_TIM_PWM_Start' not in region('2')
with tempfile.TemporaryDirectory() as d:
    code=mock+region('PD')+region('PV')+region('PFP')+region('0')+tests
    subprocess.run(['gcc','-std=gnu11','-Wall','-Werror','-x','c','-','-o',d+'/test'],input=code,text=True,check=True)
    subprocess.run([d+'/test'],check=True)
