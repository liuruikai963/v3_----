#include "zf_common_headfile.h"
#include "ano.h"

// 小端模式拆分多字节数据，取出低0字节
#define BYTE0(temp)    (*(char*)(&temp))
// 取出第1字节
#define BYTE1(temp)    (*((char*)(&temp)+1))
// 取出第2字节
#define BYTE2(temp)    (*((char*)(&temp)+2))
// 取出最高第3字节
#define BYTE3(temp)    (*((char*)(&temp)+3))

// 示波器通信串口，使用串口3
#define UART_N UART_3

// 串口发送数据缓存数组
uint8 BUFF[40];

//-------------------------------------------------------------------------------------------------------------------
//  @brief      向上位机示波器发送2个int16类型波形数据
//  @param      position        数据通道编号
//  @param      A               待发送int16变量1
//  @param      B               待发送int16变量2
//  @return     void
//  @note       通信协议帧格式：0xAA帧头 + 0xFF设备地址 + 通道号 + 数据长度 + 数据字节 + 累加和校验 + 二次累加校验
//              数据采用小端模式拆分高低字节
//-------------------------------------------------------------------------------------------------------------------
void send_datawave_int16(uint16 position,int16 A,int16 B)
{
    int i;
    uint8 sumcheck = 0;    // 一次累加和校验
    uint8 addcheck = 0;    // 二次滚动累加校验
    uint8 _cnt=0;

    BUFF[_cnt++]=0xAA;     // 帧头标志
    BUFF[_cnt++]=0xFF;     // 目标设备地址
    BUFF[_cnt++]=position; // 数据通道编号
    BUFF[_cnt++]=4;        // 有效数据字节长度（2个int16共4字节）

    // 拆分int16变量A，小端存储：低字节先发，高字节后发
    BUFF[_cnt++]=BYTE0(A);
    BUFF[_cnt++]=BYTE1(A);
    // 拆分int16变量B
    BUFF[_cnt++]=BYTE0(B);
    BUFF[_cnt++]=BYTE1(B);

    // 计算双校验和，校验范围：帧头到全部数据区
    for(i=0;i<BUFF[3]+4;i++)
    {
        sumcheck+=BUFF[i];
        addcheck+=sumcheck;
    }
    BUFF[_cnt++]=sumcheck;  // 存入一级校验
    BUFF[_cnt++]=addcheck;  // 存入二级滚动校验

    // ANO_DT_Send_Data(BUFF, _cnt); // 原ANO上位机发送接口，已改用原生串口发送
    uart_write_buffer(UART_N,BUFF, _cnt);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      向上位机示波器发送3个float浮点波形数据
//  @param      position        数据通道编号
//  @param      A               待发送float变量1
//  @param      B               待发送float变量2
//  @param      C               待发送float变量3
//  @return     void
//  @note       float占4字节，3个浮点共12字节有效数据；小端字节序拆分，双校验和防丢包
//-------------------------------------------------------------------------------------------------------------------
void send_datawave_float(uint16 position,float A,float B,float C)
{
    int i;
    uint8 sumcheck = 0;
    uint8 addcheck = 0;
    uint8 _cnt=0;

    BUFF[_cnt++]=0xAA;     // 帧头标志
    BUFF[_cnt++]=0xFF;     // 目标设备地址
    BUFF[_cnt++]=position; // 数据通道编号
    BUFF[_cnt++]=0x0C;     // 有效数据长度12字节（3个float，每个4字节）

    // 拆分浮点A，小端模式逐字节填充
    BUFF[_cnt++]=BYTE0(A);
    BUFF[_cnt++]=BYTE1(A);
    BUFF[_cnt++]=BYTE2(A);
    BUFF[_cnt++]=BYTE3(A);
    // 拆分浮点B
    BUFF[_cnt++]=BYTE0(B);
    BUFF[_cnt++]=BYTE1(B);
    BUFF[_cnt++]=BYTE2(B);
    BUFF[_cnt++]=BYTE3(B);
    // 拆分浮点C
    BUFF[_cnt++]=BYTE0(C);
    BUFF[_cnt++]=BYTE1(C);
    BUFF[_cnt++]=BYTE2(C);
    BUFF[_cnt++]=BYTE3(C);

    // 计算两级校验和
    for(i=0;i<BUFF[3]+4;i++)
    {
        sumcheck+=BUFF[i];
        addcheck+=sumcheck;
    }
    BUFF[_cnt++]=sumcheck;
    BUFF[_cnt++]=addcheck;

    // ANO_DT_Send_Data(BUFF, _cnt); // 原ANO协议发送接口注释
    uart_write_buffer(UART_N,BUFF, _cnt);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      向上位机示波器发送3个int32长整型波形数据
//  @param      position        数据通道编号
//  @param      A               待发送int32变量1
//  @param      B               待发送int32变量2
//  @param      C               待发送int32变量3
//  @return     void
//  @note       int32占4字节，三组共12字节有效数据；串口3打包发送，双校验保证数据可靠
//-------------------------------------------------------------------------------------------------------------------
void send_datawave_int32(uint16 position,int32 A,int32 B,int32 C)
{
    int i;
    uint8 sumcheck = 0;
    uint8 addcheck = 0;
    uint8 _cnt=0;

    BUFF[_cnt++]=0xAA;     // 帧头标志
    BUFF[_cnt++]=0xFF;     // 目标设备地址
    BUFF[_cnt++]=position; // 数据通道编号
    BUFF[_cnt++]=0x0C;     // 有效数据长度12字节（3个int32，每个4字节）

    // 拆分int32变量A，小端模式
    BUFF[_cnt++]=BYTE0(A);
    BUFF[_cnt++]=BYTE1(A);
    BUFF[_cnt++]=BYTE2(A);
    BUFF[_cnt++]=BYTE3(A);
    // 拆分int32变量B
    BUFF[_cnt++]=BYTE0(B);
    BUFF[_cnt++]=BYTE1(B);
    BUFF[_cnt++]=BYTE2(B);
    BUFF[_cnt++]=BYTE3(B);
    // 拆分int32变量C
    BUFF[_cnt++]=BYTE0(C);
    BUFF[_cnt++]=BYTE1(C);
    BUFF[_cnt++]=BYTE2(C);
    BUFF[_cnt++]=BYTE3(C);

    // 计算两级累加校验和
    for(i=0;i<BUFF[3]+4;i++)
    {
        sumcheck+=BUFF[i];
        addcheck+=sumcheck;
    }
    BUFF[_cnt++]=sumcheck;
    BUFF[_cnt++]=addcheck;

    // ANO_DT_Send_Data(BUFF, _cnt); // 原思飞上位机ANO数据发送接口
    uart_write_buffer(UART_N,BUFF, _cnt);
}
