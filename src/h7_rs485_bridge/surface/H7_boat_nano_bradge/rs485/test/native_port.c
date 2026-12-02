/* Test IO/time only: production protocol, scheduler, RC arbiter and motors run unchanged. */
#include "bus_app.h"
#include "bus_port.h"
#include "bus_protocol.h"
#include "host_control.h"
#include "remote_control.h"
#include "rc_input.h"
#include "motor_hw.h"
#include "imu.h"
#include <string.h>
#if BUS_NODE == 1
#include "sbus_port.h"
int SbusPort_TakeFault(void){return 0;}
int SbusPort_Read(uint8_t *b,uint32_t *at){(void)b;(void)at;return 0;}
#endif
static uint32_t now_ms, rx_at, boot=10;
static uint8_t rx[512],tx[512];
static unsigned rx_size,rx_pos,tx_size;
static uint16_t outputs[5];
static uint8_t brush;
/* Feed normal 24-byte IMU packets through the firmware parser. */
static uint8_t stream_imu = 1;
static int16_t yaw;
int ImuPort_Init(void){return 1;}
int ImuPort_ReadByte(uint8_t *b,uint32_t *at){(void)b;(void)at;return 0;}
int ImuPort_TakeFault(void){return 0;}
void Test_Imu(int enabled,int16_t yaw_cd){stream_imu=enabled;yaw=yaw_cd;}
static void sample_imu(uint32_t at) {
    uint8_t packet[24] = {0xa5,0xa5};
    unsigned i;
    Bus_Write16(packet+14,(uint16_t)yaw);
    Bus_Write16(packet+22,(uint16_t)yaw);
    for(i=0;i<sizeof(packet);++i) Imu_InputByte(packet[i],at);
}
uint32_t BootStore_Next(void){return boot++;}
int Port_Init(void){return 1;}
uint32_t Port_Now(void){return now_ms;}
int Port_Idle(void){return 1;}
uint32_t Port_Quiet(void){return now_ms-rx_at;}
int Port_Service(void){return 0;}
int Port_Read(uint8_t *b,uint32_t *at){if(rx_pos==rx_size)return 0;*b=rx[rx_pos++];*at=rx_at;return 1;}
int Port_Send(const uint8_t *data,uint16_t size){if(tx_size)return 0;memcpy(tx,data,size);tx_size=size;return 1;}
int MotorHw_Init(void){return 1;}
uint32_t MotorHw_NowMs(void){return now_ms;}
void MotorHw_PrepareSafePins(void){}
void MotorHw_EmergencyStop(void){
 unsigned i;brush=0;
#if BUS_NODE == 1 || defined(FLEET_BLUE)
 for(i=0;i<5;i++)outputs[i]=1500;
#else
 for(i=0;i<5;i++)outputs[i]=0;outputs[MOTOR_TOP]=1000;
#endif
}
#if BUS_NODE == 1
void MotorHw_SetPulses(const uint16_t p[MOTOR_COUNT]){memcpy(outputs,p,10);}
void MotorHw_SetBrush(uint8_t ph,uint8_t duty){(void)ph;brush=duty;}
#elif defined(FLEET_BLUE)
void MotorHw_SetPulses(const uint16_t p[MOTOR_COUNT]){memcpy(outputs,p,sizeof(*p)*MOTOR_COUNT);}
#else
void MotorHw_SetBldc(MotorId id,uint8_t fr,uint8_t duty){(void)fr;outputs[id]=duty;}
void MotorHw_SetTopPulse(uint16_t pulse){outputs[MOTOR_TOP]=pulse;}
#endif
void Test_Init(void){now_ms=rx_at=rx_size=rx_pos=tx_size=0;Motor_Init();Imu_Init();BusApp_Init();}
void Test_Advance(uint32_t at){now_ms=at;if(stream_imu && at%20==0)sample_imu(at);Imu_Process(at);RcInput_Process(at);BusApp_Process(at);Remote_Process(at);HostControl_Process(at);Motor_Process();}
void Test_Inject(const uint8_t *data,unsigned n,uint32_t at){memcpy(rx,data,n);rx_size=n;rx_pos=0;rx_at=at;}
unsigned Test_Read(uint8_t *data){unsigned n=tx_size;memcpy(data,tx,n);tx_size=0;return n;}
unsigned Test_Output(unsigned id){return outputs[id];}
unsigned Test_Brush(void){return brush;}
void Test_RC(int x,int y,int ux,int uy,uint32_t at){
 unsigned i;for(i=0;i<16;i++)g_rc_input.servo[i]=1500;
 g_rc_input.servo[0]=ux;g_rc_input.servo[1]=uy;
 g_rc_input.servo[2]=y;g_rc_input.servo[3]=x;
 g_rc_input.servo[4]=1500;g_rc_input.servo[5]=1050;
 g_rc_input.servo[6]=1050;g_rc_input.servo[9]=1050;g_rc_input.servo[10]=1050;
 g_rc_input.servo[13]=1500;
 for(i=0;i<16;i++)g_rc_input.raw[i]=(uint16_t)(1002+(g_rc_input.servo[i]-1500)*8/5);
 g_rc_input.at=at;g_rc_input.sequence++;g_rc_input.have_sequence=g_rc_input.valid=1;g_rc_input.flags=1;
}
