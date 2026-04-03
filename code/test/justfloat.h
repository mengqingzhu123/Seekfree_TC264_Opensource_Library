/*
 * justfloat.h
 *
 * vofa+ JustFloat 协议调试发送接口
 * 用于通过无线串口向上位机（vofa+）发送实时波形数据
 */

#ifndef CODE_TEST_JUSTFLOAT_H_
#define CODE_TEST_JUSTFLOAT_H_

#include "zf_common_headfile.h"

void Float_to_Byte(float f, unsigned char byte[]);
void JustFloat_Test_one(float a);
void JustFloat_Test_two(float a, float b);
void JustFloat_Test_three(float a, float b, float c);
void JustFloat_Test_four(float a, float b, float c, float d);

#endif /* CODE_TEST_JUSTFLOAT_H_ */
