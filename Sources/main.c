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
static LCV_WarpPlan g_bev_plan;                          // 预计算计划（初始化时算一次，每帧只读）
static LCV_s32 g_bev_status;                             // LCV_OK = 可用；否则为失败/配置错误码

/*
 * 帧同步提示（接入摄像头驱动时）：
 *   g_cam_frame 是单缓冲，没有帧就绪标志；如果驱动在中断/DMA 里写它、主循环同时在
 *   warp，会读到“上半帧旧 + 下半帧新”的撕裂帧。建议改成两块缓冲：
 *     驱动：写 buf[wr] 完成 -> g_cam_ready = 1
 *     主循环：if (g_cam_ready) { g_cam_ready = 0; App_BirdseyeFrame(buf[rd]); 交换 rd/wr; }
 *   g_cam_ready 需要 volatile（中断里写、主循环里读）。
 */

static void App_BirdseyeInit(void);
static LCV_s32 App_BirdseyeFrame(void);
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
    App_BirdseyeInit();                 // 计算一次俯视图计划（含 ROI 是否在视野内的检查）
    (void)App_BirdseyeFrame();          // 空帧冒烟一次；接入摄像头驱动后改成每个新帧调用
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
    if (us == 0u)
    {
        return;                         // us=0 时原 do-while 会回绕成 65536 次（约几十 ms）
    }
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

    if (ms == 0u)
    {
        return;                         // 同上：ms=0 时原 do-while 会回绕成 65536 次
    }
    do
    {
        i = MAIN_Fosc / 6000;
        while (--i);
    } while (--ms);
}


//<<AICUBE_USER_FUNCTION_IMPLEMENT_BEGIN>>
// 在此添加用户函数实现代码  

////////////////////////////////////////
// 初始化俯视图计划（相机高度/安装角/ROI 固定时只需算一次）
// 示例参数请按实际摄像头修改；几何约定见 LiteCV/README.md
// 这里顺带做两件事：
//   1) 把 H 的求逆/归一化/定点化留在初始化阶段（每帧只剩整数运算）
//   2) 检查 ROI 是否全部落在相机视野内（roi_corners_in 必须为 4）
////////////////////////////////////////
static void App_BirdseyeInit(void)
{
    LCV_Camera cam;
    LCV_GroundRoi roi;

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
    roi.y_min =  300.0f;                // 近端距离。原来写 120 时，ROI 最近的一截在地面
                                        // 投影到图像最下一行之外（v≈188 > 119），俯视图
                                        // 最下面约 17% 的行恒为边界常数；300 起四角都在画面内
    roi.y_max = 1100.0f;                // 远端距离

    g_bev_status = LCV_WarpPlanInitBirdseye(&g_bev_plan, APP_CAM_W, APP_CAM_H,
                                            APP_BEV_W, APP_BEV_H,
                                            &cam, &roi, LCV_FMT_GRAY8,
                                            LCV_INTER_LINEAR, LCV_BORDER_CONSTANT, 0);
    if (g_bev_status == LCV_OK && g_bev_plan.roi_corners_in != 4u)
    {
        // ROI 有角点落在相机画面外：超出部分会被填成边界常数（无效数据）。
        // 按上面参数，roi_corners_in 应为 4；否则检查 ROI / 相机高度 / 俯仰角 / 焦距。
        g_bev_status = LCV_ERR_GEOMETRY;
    }
}

////////////////////////////////////////
// 处理一帧：摄像头驱动把一帧灰度图写入 g_cam_frame 后调用
// 结果在 g_bev_frame 中；返回 LCV_OK 表示这一帧俯视图有效
////////////////////////////////////////
static LCV_s32 App_BirdseyeFrame(void)
{
    LCV_Image src;
    LCV_Image dst;

    if (g_bev_status != LCV_OK)
    {
        return g_bev_status;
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

    return LCV_WarpPlanRun(&src, &dst, &g_bev_plan);
}
//<<AICUBE_USER_FUNCTION_IMPLEMENT_END>>


