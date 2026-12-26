//<<AICUBE_USER_HEADER_REMARK_BEGIN>>
////////////////////////////////////////
// 在此添加用户文件头说明信息  
// 文件名称: mathlib.c
// 文件描述: 
// 文件版本: V1.0
// 修改记录:
//   1. (2026-12-25) 创建文件
////////////////////////////////////////
//<<AICUBE_USER_HEADER_REMARK_END>>


#include "config.h"


//<<AICUBE_USER_INCLUDE_BEGIN>>
// 在此添加用户头文件包含  
//<<AICUBE_USER_INCLUDE_END>>


//<<AICUBE_USER_GLOBAL_DEFINE_BEGIN>>
// 在此添加用户全局变量定义、用户宏定义以及函数声明  
//<<AICUBE_USER_GLOBAL_DEFINE_END>>



////////////////////////////////////////
// 数学库初始化函数
// 入口参数: 无
// 函数返回: 无
// 
// TFPU 初始化
//  1. 本函数必须使用优化等级 1 及以上；
//     等级 0 会生成MOV A, #N; MOV DMAIR, A，不会触发 TFPU。
//  2. 时钟源二选一：注释掉不用的那一行。
//     0x3F = PLL 时钟（与 CPU 异步，TFPU 速度更快）
//     0x3E = 系统时钟（与 CPU 同步，速度较慢）
//  3. 0x31 / 0x32 不能省略，否则第一次浮点运算仍可能返回 0。
////////////////////////////////////////
#pragma save
#pragma optimize (3)
void MATHLIB_Init(void)
{
    TFPU_CLK_SYSCLK();                  //选择系统时钟作为TFPU时钟
//  TFPU_CLK_HSIOCK();                  //选择高速外设时钟作为TFPU时钟
    TFPU_InitCoproc();                  //初始化TFPU协处理器
    TFPU_ClearStatus();                 //清除TFPU初始化产生的异常

    //<<AICUBE_USER_MATHLIB_INITIAL_BEGIN>>
    // 在此添加用户初始化代码  
    //<<AICUBE_USER_MATHLIB_INITIAL_END>>
}
#pragma restore



//<<AICUBE_USER_FUNCTION_IMPLEMENT_BEGIN>>
// 在此添加用户函数实现代码  
//<<AICUBE_USER_FUNCTION_IMPLEMENT_END>>


