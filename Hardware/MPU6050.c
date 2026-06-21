#include "stm32f10x.h"                  // Device header
#include "I2C.h"
#include "MPU6050_Reg.h"
#include "Timer.h"//必须
#include "math.h"
//#include "Serial.h"
#include "Delay.h"
#include "OLED.h"

#define MPU6050_ADDRESS		0xD0		//MPU6050的I2C从机地址
extern volatile uint32_t My_T;
uint32_t abc=0;//静止纠正计次

int32_t n = 70000;

uint32_t G;//总加速度
uint32_t G_Average;

#define GYRO_2000DPS_LSB_PER_DPS  16.4f
#define YAW_SCALE_CORRECTION       1.10f

static float t_0=0.5;//仅供Pitch/Roll旧算法使用

int16_t AX, AY, AZ, GX, GY, GZ;//各加速度及角速度

static float Yaw_Cal = 0	;//各欧拉角静态补偿值
static float Pitch_Cal = 0;
static float Roll_Cal = 0;

void MPU6050_WaitEvent(I2C_TypeDef* I2Cx, uint32_t I2C_EVENT)
{
	uint32_t Timeout;
	Timeout = 10000;
	while (I2C_CheckEvent(I2Cx, I2C_EVENT) != SUCCESS)
	{
		Timeout --;
		if (Timeout == 0)
		{
			break;
		}
	}
}

void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data)
{
	I2C_GenerateSTART(I2C2, ENABLE);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_MODE_SELECT);
	
	I2C_Send7bitAddress(I2C2, MPU6050_ADDRESS, I2C_Direction_Transmitter);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);
	
	I2C_SendData(I2C2, RegAddress);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_TRANSMITTING);
	
	I2C_SendData(I2C2, Data);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_TRANSMITTED);
	
	I2C_GenerateSTOP(I2C2, ENABLE);
}

uint8_t MPU6050_ReadReg(uint8_t RegAddress)
{
	uint8_t Data;
	
	I2C_GenerateSTART(I2C2, ENABLE);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_MODE_SELECT);
	
	I2C_Send7bitAddress(I2C2, MPU6050_ADDRESS, I2C_Direction_Transmitter);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);
	
	I2C_SendData(I2C2, RegAddress);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_TRANSMITTED);
	
	I2C_GenerateSTART(I2C2, ENABLE);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_MODE_SELECT);
	
	I2C_Send7bitAddress(I2C2, MPU6050_ADDRESS, I2C_Direction_Receiver);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED);
	
	I2C_AcknowledgeConfig(I2C2, DISABLE);
	I2C_GenerateSTOP(I2C2, ENABLE);
	
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_RECEIVED);
	Data = I2C_ReceiveData(I2C2);
	
	I2C_AcknowledgeConfig(I2C2, ENABLE);
	
	return Data;
}

void MPU6050_Init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C2, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	I2C_InitTypeDef I2C_InitStructure;
	I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;
	I2C_InitStructure.I2C_ClockSpeed = 50000;
	I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2;
	I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;
	I2C_InitStructure.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
	I2C_InitStructure.I2C_OwnAddress1 = 0x00;
	I2C_Init(I2C2, &I2C_InitStructure);
	
	I2C_Cmd(I2C2, ENABLE);
	
	MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);
	MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);
	MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x09);
	MPU6050_WriteReg(MPU6050_CONFIG, 0x06);
	MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x18);
	MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x10);
}

uint8_t MPU6050_GetID(void)
{
	return MPU6050_ReadReg(MPU6050_WHO_AM_I);
}

void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ, 
						int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
	uint8_t DataH, DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_L);
	*AccX = (DataH << 8) | DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_ACCEL_YOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_YOUT_L);
	*AccY = (DataH << 8) | DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_ACCEL_ZOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_ZOUT_L);
	*AccZ = (DataH << 8) | DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_GYRO_XOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_GYRO_XOUT_L);
	*GyroX = (DataH << 8) | DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_GYRO_YOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_GYRO_YOUT_L);
	*GyroY = (DataH << 8) | DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_GYRO_ZOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_GYRO_ZOUT_L);
	*GyroZ = (DataH << 8) | DataL;
}

/*
	* 函    数：更新各角速度及角速度
  * 参    数：无
  * 参    数：无
  * 返 回 值：无
***********************************************
	* 注：使用float MPU6050_GetYaw(void);
						float MPU6050_GetPitch(void);
						float MPU6050_GetRoll(void);
						之前必要调用此函数
***********************************************
*/

void MPU6050_Refresh(void){//更新各角速度及角速度
	MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
}

/*
	* 函    数：刷新总加速度G
  * 参    数：各加速度及角速度
  * 返 回 值：无
*/

void MPU6050_Refresh_G (int16_t AX,int16_t AY,int16_t AZ,int16_t GX,int16_t GY,int16_t GZ){	
	static uint16_t i = 0;
	static uint32_t G_[10] = {0};//平均总数
	static uint32_t Sum = 0;//和
	
	Sum -= G_[i];//移除旧数据
	
	G_[i] = AX*AX + AY*AY + AZ*AZ;//单此总加速度
	Sum += G_[i];
	
	i++;
	if (i >= 10){
		i = 0;
	}
	
	G = Sum / 10;//平均总加速度
}

/*
	* 函    数：Yaw角度获取（纯积分，运动时的靳准度不能看）
  * 参    数：无
  * 参    数：无
  * 返 回 值：Yaw角度
*/

float MPU6050_GetYaw(void){
	static uint32_t last_tick = 0;
	static float Yaw_float = 0;//最终角度
	uint32_t now = My_T;
	uint32_t elapsed_ms;
	
	if (last_tick == 0) {
		last_tick = now;
		return Yaw_float;
	}

	elapsed_ms = now - last_tick;
	if (elapsed_ms >= 5) {
		/*
		 * GYRO_CONFIG=0x18 selects +/-2000 dps, whose sensitivity is
		 * 16.4 LSB/(degree/s).  Integrate using the real elapsed time.
		 */
		if (elapsed_ms > 100) elapsed_ms = 100;
		Yaw_float += (((float)GZ + Yaw_Cal) / GYRO_2000DPS_LSB_PER_DPS)
		             * YAW_SCALE_CORRECTION
		             * ((float)elapsed_ms / 1000.0f);
		
		while (Yaw_float > 180.0f) Yaw_float -= 360.0f;//限定角度变化范围
		while (Yaw_float < -180.0f) Yaw_float += 360.0f;
		
		last_tick = now;
	}
	return Yaw_float;//返回角度
}

/*
	* 函    数：Pitch角度获取（类卡尔曼滤波 动态互补滤波）
  * 参    数：无
  * 返 回 值：Yaw角度
*/

float MPU6050_GetPitch(void){//求解Pitch（俯仰角）
	static uint32_t Nxt = 0;//下次执行的时间刻
	static float Pitch_float_g = 0.0f;//角速度角
	static float Pitch_float_a = 0.0f;//加速度角
	static float Pitch_float = 0.0f;//最终俯仰角
  static float Pitch_g_e = 1.0f;//
	static float Pitch_g_e_Old = 1.0f;
	static float Pitch_a_e = 0.2f;
	static float K_k = 0;
	
	if (My_T > Nxt){
		Pitch_float_g += ((float)GX+Pitch_Cal) * 0.005f*t_0;//角速度积分求角速度角  （Pitch_Cal）为纠正数值  （0.0075f）本应该是0.005 s即采样时间 但因个人手中的MPU6050有所误差 实际旋转90度测量仅有60度故在此*1.5
	
		Pitch_float_a = atan2(AY,AZ)/3.1415926*180;//求加速度角
		
		MPU6050_Refresh_G (AX, AY, AZ, GX, GY, GZ);
		if (G>G_Average-n&&G<G_Average+n&&AX<3900&&AX>-3900&&AY<3900&&AY>-3900){
			Pitch_float_g = Pitch_float_g * 0.85f + Pitch_float_a * 0.15f;
			abc++;
			
//			static uint32_t Nxt_Cal =0;
//			if (My_T > Nxt_Cal){
//				Pitch_float_g=Pitch_float_a;
//				Nxt_Cal = My_T + 1000;
//			}	
		}
		
		K_k = Pitch_g_e_Old/(Pitch_g_e_Old + Pitch_a_e);
		Pitch_float = Pitch_float_g + (K_k * (Pitch_float_a - Pitch_float_g));
		Pitch_g_e = (1 - K_k) * Pitch_g_e_Old;
		Pitch_g_e_Old = Pitch_g_e;
		
		if (Pitch_float > 180.0f) Pitch_float -= 360.0f;//限定角度范围
		if (Pitch_float < -180.0f) Pitch_float += 360.0f;
		
		Nxt = My_T + 5;//采样在周期5ms
	}
	return Pitch_float;//输出俯仰角
}

float MPU6050_GetRoll(void){//求解翻滚角（Roll）
	static uint32_t Nxt = 0;//下次执行时刻
	static float Roll_float_g = 0;//角速度角
	static float Roll_float_a = 0;//加速度角
	static float Roll_float = 0;//最终Roll角
	static float Roll_g_e = 1.0f;
	static float Roll_g_e_Old = 1.0f;
	static float Roll_a_e = 0.2f;
	static float K_k = 0;
    
	if (My_T > Nxt){
		Roll_float_g -= ((float)GY+Roll_Cal) * 0.005f*t_0;//角速度积分求角速度角  （Roll_Cal）为纠正数值  （0.0075f）本应该是0.005 s即采样时间 但因个人手中的MPU6050有所误差 实际旋转90度测量仅有60度故在此*1.5
		
		Roll_float_a = atan2(AX,AZ)/3.1415926*180;//求加速度角
		
		MPU6050_Refresh_G (AX, AY, AZ, GX, GY, GZ);
		if (G>G_Average-n&&G<G_Average+n&&AX<3900&&AX>-3900&&AY<3900&&AY>-3900){
			Roll_float_g = Roll_float_g * 0.90f + Roll_float_a * 0.10f;
//			static uint32_t Nxt_Cal =0;
//			if (My_T > Nxt_Cal){
//				Roll_float_g=Roll_float_a;
//				Nxt_Cal = My_T + 1000;
//			}	
			
		}
		
		K_k = Roll_g_e_Old/(Roll_g_e_Old + Roll_a_e);
		Roll_float = Roll_float_g + (K_k * (Roll_float_a - Roll_float_g));
		Roll_g_e = (1 - K_k) * Roll_g_e_Old;
		Roll_g_e_Old = Roll_g_e;
	
		if (Roll_float > 180.0f) Roll_float -= 360.0f;//限定角度范围
		if (Roll_float < -180.0f) Roll_float += 360.0f;
		
		Nxt = My_T + 5;//采样周期5ms
	}
	return Roll_float;
}

void MPU6050_Cal(void) {//纠正函数静态误差补偿极大减少自飘速度
	int32_t Sum_GX = 0, Sum_GY = 0, Sum_GZ = 0;//各角速度总误差
	uint32_t Sum_G = 0;
	int16_t samples = 300;  // 配合预热，在启动速度与零偏精度间折中
	uint32_t G_; 
	
//	Serial_Printf("Please keep MPU6050 still...\r\n");//串口打印
	
	for(uint16_t i = 0; i < samples; i++) {//误差累计
		MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
		G_= AX*AX + AY*AY + AZ*AZ;
		
		Sum_GX += GX;
		Sum_GY += GY;
		Sum_GZ += GZ;
		Sum_G += G_;
		
		Delay_ms(5);//采样时间
	}
	
	Pitch_Cal = -(float)Sum_GX / samples;//求出各角速度误差补偿指
	Roll_Cal = -(float)Sum_GY / samples;
	Yaw_Cal = -(float)Sum_GZ / samples;
	G_Average = Sum_G / samples;
	
//	Serial_Printf ("Yaw_Cal: %.2f\n", Yaw_Cal);//打印误差补偿值
//	Serial_Printf ("Pitch_Cal: %.2f\n", Pitch_Cal);
//	Serial_Printf ("Roll_Cal: %.2f\n", Roll_Cal);
	
}

