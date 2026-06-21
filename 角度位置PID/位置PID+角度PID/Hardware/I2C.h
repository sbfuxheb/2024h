#ifndef __I2C_H
#define __I2C_H

void MyI2C_Init(void);
void I2C_Start(void);
void I2C_Stop(void);
void I2C_SendByte(uint8_t Byte);
uint8_t I2C_ReceiveByte(void);
void I2C_SendAck(uint8_t AckBit);
uint8_t I2C_ReceiveAck(void);
void I2C_WriteReg(uint8_t Address,uint8_t RegAddress, uint8_t Data);//用I2C在某模块某寄存器内部写一个字节
uint8_t I2C_ReadReg(uint8_t Address,uint8_t RegAddress);//用I2C在某模块某寄存器内部读一个字节

#endif
