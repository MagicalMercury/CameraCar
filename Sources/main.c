//<<AICUBE_USER_HEADER_REMARK_BEGIN>>
////////////////////////////////////////
// 在此添加用户文件头说明信息  
// 文件名称: main.c
// 文件描述: 
// 文件版本: V1.0
// 修改记录:
//   1. (2026-12-25) 创建文件
////////////////////////////////////////
//<<AICUBE_USER_HEADER_REMARK_END>>


#include "config.h"                     //默认已包含stdio.h、intrins.h等头文件


//<<AICUBE_USER_INCLUDE_BEGIN>>
// 在此添加用户头文件包含  
#include "litecv.h"                     // LiteCV：透视 / 俯视图
//<<AICUBE_USER_INCLUDE_END>>


//<<AICUBE_USER_GLOBAL_DEFINE_BEGIN>>
// 在此添加用户全局变量定义、用户宏定义以及函数声明  
// LiteCV 俯视图示例：输入 160x120 灰度相机帧，输出 96x64 俯视图
#define APP_CAM_W       160u
#define APP_CAM_H       120u
#define APP_BEV_W       96u
#define APP_BEV_H       64u

static LCV_u8 xdata g_cam_frame[APP_CAM_W * APP_CAM_H];  // 摄像头驱动填充此帧
static LCV_u8 xdata g_bev_frame[APP_BEV_W * APP_BEV_H];  // 俯视图输出
static LCV_Mat3 g_bev_H;                                 // 源相机像素 -> 俯视图像素
static LCV_u8 g_bev_ready;                               // 1 = g_bev_H 有效

static void App_BirdseyeInit(void);
static void App_BirdseyeFrame(void);
//<<AICUBE_USER_GLOBAL_DEFINE_END>>



////////////////////////////////////////
// 项目主函数
// 入口参数: 无
// 函数返回: 无
////////////////////////////////////////
void main(void)
{
    //<<AICUBE_USER_MAIN_INITIAL_BEGIN>>
    // 在此添加用户主函数初始化代码  
    //<<AICUBE_USER_MAIN_INITIAL_END>>

    SYS_Init();

    //<<AICUBE_USER_MAIN_CODE_BEGIN>>
    // 在此添加主函数中运行一次的用户代码  
        App_BirdseyeInit();                 // 计算一次俯视图映射
    App_BirdseyeFrame();                // 空帧冒烟一次；接入摄像头驱动后改成每个新帧调用
//<<AICUBE_USER_MAIN_CODE_END>>

    while (1)
    {
        WDT_Clear();                    //清看门狗定时器
        USBLIB_OUT_Done();              //查询方式处理USB接收的数据

        //<<AICUBE_USER_MAIN_LOOP_BEGIN>>
        // 在此添加主函数中用户主循环代码  
        //<<AICUBE_USER_MAIN_LOOP_END>>
    }
}

////////////////////////////////////////
// 系统初始化函数
// 入口参数: 无
// 函数返回: 无
////////////////////////////////////////
void SYS_Init(void)
{
    EnableAccessXFR();                  //使能访问扩展XFR
    AccessCodeFastest();                //设置最快速度访问程序代码
    AccessIXramSpeed(1);                //设置访问内部XDATA的速度（如果不使能DMA，可将参数设置为0）
    IAP_SetTimeBase();                  //设置IAP等待参数,产生1us时基

    //<<AICUBE_USER_PREINITIAL_CODE_BEGIN>>
    // 在此添加用户预初始化代码  
    //<<AICUBE_USER_PREINITIAL_CODE_END>>

    PORT3_Init();                       //P3口初始化
    CLK_Init();                         //时钟模块初始化
    CRE_Init();                         //自动追频模块初始化
    WDT_Init();                         //看门狗初始化
    LVR_Init();                         //低压复位初始化
    IAP_Init();                         //EEPROM初始化
    delay_ms(1);
    USBLIB_Init();                      //USB库初始化
    delay_ms(1);
    MATHLIB_Init();                     //MATH库初始化
    CRC_Init();                         //CRC初始化

    //<<AICUBE_USER_INITIAL_CODE_BEGIN>>
    // 在此添加用户初始化代码  
    //<<AICUBE_USER_INITIAL_CODE_END>>

    EnableGlobalInt();                  //使能全局中断
}

////////////////////////////////////////
// 微秒延时函数
// 入口参数: us (设置延时的微秒值)
// 函数返回: 无
////////////////////////////////////////
void delay_us(uint16_t us)
{
    do
    {
        NOP(40);
        NOP(2);                         //(MAIN_Fosc + 500000) / 1000000 - 6
    } while (--us);
}


////////////////////////////////////////
// 毫秒延时函数
// 入口参数: ms (设置延时的毫秒值)
// 函数返回: 无
////////////////////////////////////////
void delay_ms(uint16_t ms)
{
    uint16_t i;

    do
    {
        i = MAIN_Fosc / 6000;
        while (--i);
    } while (--ms);
}


//<<AICUBE_USER_FUNCTION_IMPLEMENT_BEGIN>>
// 在此添加用户函数实现代码  

////////////////////////////////////////
// 初始化俯视图映射（相机高度/安装角/ROI 固定时只需算一次）
// 示例参数请按实际摄像头修改；几何约定见 LiteCV/README.md
////////////////////////////////////////
static void App_BirdseyeInit(void)
{
    LCV_Camera cam;
    LCV_GroundRoi roi;
    LCV_s32 ret;

    cam.fx = 120.0f;                    // 焦距(像素) = 焦距(mm) / 像元尺寸(mm)
    cam.fy = 120.0f;
    cam.cx = (float)(APP_CAM_W - 1u) * 0.5f;
    cam.cy = (float)(APP_CAM_H - 1u) * 0.5f;
    cam.height = 300.0f;                // 相机离地高度（与 ROI 同单位，如 mm）
    cam.pitch = LCV_DEG2RAD(20.0f);     // 光轴向下俯仰 20 度
    cam.roll = 0.0f;
    cam.yaw = 0.0f;

    roi.x_min = -250.0f;                // 俯视图覆盖的地面矩形：横向 ±250
    roi.x_max =  250.0f;
    roi.y_min =  120.0f;                // 近端距离
    roi.y_max = 1100.0f;                // 远端距离

    g_bev_ready = 0u;
    ret = LCV_BirdseyeHomography(&cam, &roi, APP_BEV_W, APP_BEV_H, &g_bev_H);
    if (ret == LCV_OK)
    {
        g_bev_ready = 1u;
    }
}

////////////////////////////////////////
// 处理一帧：摄像头驱动把一帧灰度图写入 g_cam_frame 后调用
// 结果在 g_bev_frame 中；返回码被忽略（可按需检查）
////////////////////////////////////////
static void App_BirdseyeFrame(void)
{
    LCV_Image src;
    LCV_Image dst;

    if (g_bev_ready == 0u)
    {
        return;
    }
    src.pixels = g_cam_frame;
    src.width = APP_CAM_W;
    src.height = APP_CAM_H;
    src.stride = 0;
    src.format = LCV_FMT_GRAY8;

    dst.pixels = g_bev_frame;
    dst.width = APP_BEV_W;
    dst.height = APP_BEV_H;
    dst.stride = 0;
    dst.format = LCV_FMT_GRAY8;

    (void)LCV_WarpPerspective(&src, &dst, &g_bev_H,
                              LCV_INTER_LINEAR, LCV_BORDER_CONSTANT, 0,
                              LCV_WARP_DEFAULT);
}
//<<AICUBE_USER_FUNCTION_IMPLEMENT_END>>


