/*
 * justfloat.c
 *
 * vofa+ JustFloat 协议实现
 * 每帧由 N×4字节浮点数 + 4字节帧尾（0x00 0x00 0x80 0x7F）组成
 * 通过无线串口发送，vofa+ 上位机可实时显示波形
 */

#include "justfloat.h"

typedef union
{
    float         fdata;
    unsigned long ldata;
} FloatLongType;

void Float_to_Byte(float f, unsigned char byte[])
{
    FloatLongType fl;
    fl.fdata  = f;
    byte[0] = (unsigned char)(fl.ldata);
    byte[1] = (unsigned char)(fl.ldata >> 8);
    byte[2] = (unsigned char)(fl.ldata >> 16);
    byte[3] = (unsigned char)(fl.ldata >> 24);
}

void JustFloat_Test_one(float a)
{
    uint8 byte[4] = {0};
    uint8 tail[4] = {0x00, 0x00, 0x80, 0x7f};
    Float_to_Byte(a, byte);
    wireless_uart_send_buffer(byte, 4);
    wireless_uart_send_buffer(tail, 4);
}

void JustFloat_Test_two(float a, float b)
{
    uint8 byte[4] = {0};
    uint8 tail[4] = {0x00, 0x00, 0x80, 0x7f};
    Float_to_Byte(a, byte);
    wireless_uart_send_buffer(byte, 4);
    Float_to_Byte(b, byte);
    wireless_uart_send_buffer(byte, 4);
    wireless_uart_send_buffer(tail, 4);
}

void JustFloat_Test_three(float a, float b, float c)
{
    uint8 byte[4] = {0};
    uint8 tail[4] = {0x00, 0x00, 0x80, 0x7f};
    Float_to_Byte(a, byte);
    wireless_uart_send_buffer(byte, 4);
    Float_to_Byte(b, byte);
    wireless_uart_send_buffer(byte, 4);
    Float_to_Byte(c, byte);
    wireless_uart_send_buffer(byte, 4);
    wireless_uart_send_buffer(tail, 4);
}

void JustFloat_Test_four(float a, float b, float c, float d)
{
    uint8 byte[4] = {0};
    uint8 tail[4] = {0x00, 0x00, 0x80, 0x7f};
    Float_to_Byte(a, byte);
    wireless_uart_send_buffer(byte, 4);
    Float_to_Byte(b, byte);
    wireless_uart_send_buffer(byte, 4);
    Float_to_Byte(c, byte);
    wireless_uart_send_buffer(byte, 4);
    Float_to_Byte(d, byte);
    wireless_uart_send_buffer(byte, 4);
    wireless_uart_send_buffer(tail, 4);
}
