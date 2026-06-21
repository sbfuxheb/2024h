/*
 * app_usart2.c  —  8路红外循迹模块协议解析层
 *
 * 协议格式（传感器 ↔ MCU）：
 *   上行（传感器 → MCU）：
 *     数字值  $D,x1:0,x2:1,x3:0,x4:1,x5:0,x6:0,x7:1,x8:0#
 *     模拟值  $A,x1:1024,x2:3450,x3:40,x4:450,x5:110,x6:4096,x7:780,x8:80#
 *   下行（MCU → 传感器）：
 *     $<校准>,<模拟使能>,<数字使能>#
 *     校准=1 进入校准（需按模块按键）；模拟/数字=1 使能对应上报
 *
 * 使用流程（在 main 中）：
 *   1. USART2_init(115200);              // 初始化
 *   2. delay_ms(1000);                   // 等传感器上电
 *   3. send_control_data(1,0,0);         // 校准（首次需要）
 *   4. delay_ms(5000);                   // 放黑白交界处，按模块按键
 *   5. send_control_data(0,0,1);         // 切数字模式（或 0,1,0/0,1,1）
 *   6. while(1) {
 *        if (g_new_package_flag) { ... } // 消费数据
 *      }
 */
#include "app_usart2.h"
#include "bsp_usart.h"

/*===========================================================================
 * 缓冲区 & 全局变量
 *===========================================================================*/
#define Package_size  100

static u8  rx_buff[Package_size];       /* 中断逐字节缓存 */
u8  new_package[Package_size];   /* 完整一帧数据 */

volatile u8   g_new_package_flag = 0;   /* 1=新帧到达 */
u8   IR_Data_number[IR_Num];           /* 数字值（0/1） */
u16  IR_Data_Anglo[IR_Num];            /* 模拟值（0~4096） */
u8   g_Amode_Data = 0;                 /* 模拟模式使能标志 */
u8   g_Dmode_Data = 0;                 /* 数字模式使能标志 */

/*===========================================================================
 * 组帧器 — 逐字节拼装 $...# 帧
 *
 * 在 USART2_IRQHandler 中每收到一个字节调用一次。
 *        收到 '$' → 开始组新帧
 *        收到 '#' → 一帧完成 → memcpy 到 new_package → 置标志
 *        超过100字节无'#' → 丢弃（异常保护）
 *===========================================================================*/
void Deal_IR_Usart(u8 rxtemp)
{
    static u8 g_start = 0;
    static u8 step = 0;

    if (rxtemp == '$')
    {
        g_start = 1;
        step = 0;
        rx_buff[step] = rxtemp;
        step++;
    }
    else
    {
        if (g_start == 0)
            return;

        if (step >= Package_size)
        {
            g_start = 0;
            step = 0;
            memset(rx_buff, 0, Package_size);
            return;
        }

        rx_buff[step] = rxtemp;
        step++;

        if (rxtemp == '#')          /* 帧尾 */
        {
            g_start = 0;
            step = 0;
            memcpy(new_package, rx_buff, Package_size);
            g_new_package_flag = 1;
            memset(rx_buff, 0, Package_size);
        }

        if (step >= Package_size)   /* 超长保护 */
        {
            g_start = 0;
            step = 0;
            memset(rx_buff, 0, Package_size);
        }
    }
}

/*===========================================================================
 * 发送控制命令到传感器
 *
 *  adjust  1=校准（需按模块按键），0=不校准
 *  aData   1=使能模拟值上报，0=关闭
 *  dData   1=使能数字值上报，0=关闭
 *===========================================================================*/
void send_control_data(u8 adjust, u8 aData, u8 dData)
{
    u8 send_buf[8] = "$0,0,0#";

    if (adjust == 1)   send_buf[1] = '1';
    else               send_buf[1] = '0';

    if (aData == 1)   { send_buf[3] = '1';  g_Amode_Data = 1; }
    else              { send_buf[3] = '0';  g_Amode_Data = 0; }

    if (dData == 1)   { send_buf[5] = '1';  g_Dmode_Data = 1; }
    else              { send_buf[5] = '0';  g_Dmode_Data = 0; }

    USART2_Send_ArrayU8(send_buf, strlen((char*)send_buf));
}

/*===========================================================================
 * 解析数字值
 *
 * 输入：new_package = "$D,x1:0,x2:1,...#"
 * 输出：IR_Data_number[0~7] = {0,1,0,1,...}
 *===========================================================================*/
void Deal_Usart_Data(void)
{
    if (new_package[1] != 'D')
        return;                     /* 不是数字帧，跳过 */

    for (u8 i = 0; i < IR_Num; i++)
    {
        IR_Data_number[i] = new_package[6 + i * 5] - '0';
    }

    memset(new_package, 0, Package_size);
}

/*===========================================================================
 * 解析模拟值
 *
 * 输入：new_package = "$A,x1:1000,x2:3450,...#"
 * 输出：IR_Data_Anglo[0~7] = {1000,3450,...}
 *===========================================================================*/
static void splitString(char *mystrArray[], char *str, const char *delimiter)
{
    char *token = strtok(str, delimiter);
    int i = 0;
    while (token != NULL)
    {
        token = strtok(NULL, delimiter);
        mystrArray[i] = token;
        i++;
    }
}

void Deal_Usart_AData(void)
{
    char  *strArray[10];
    char  *strArraytemp[2];
    char   str_temp[Package_size] = {'\0'};
    char   mystr_temp[8][10] = {'\0'};

    if (new_package[1] != 'A')
        return;

    strncpy(str_temp, (char*)new_package, strlen((char*)new_package) - 1);

    splitString(strArray, str_temp, ", ");

    for (int i = 0; i < IR_Num; i++)
    {
        strcpy(mystr_temp[i], strArray[i]);
        splitString(strArraytemp, mystr_temp[i], ": ");
        IR_Data_Anglo[i] = atoi(strArraytemp[0]);
    }

    memset(new_package, 0, Package_size);
}
