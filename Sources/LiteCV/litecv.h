#ifndef LITECV_H
#define LITECV_H

/*
 * LiteCV 1.0 - 面向 8/16/32 位单片机（Keil C251 / STC32G）的轻量几何视觉库
 *
 * 目标：用极小的 RAM/Flash 开销，提供与 OpenCV 一致的透视变换语义：
 *   cv::getPerspectiveTransform  -> LCV_GetPerspectiveTransform
 *   cv::getAffineTransform       -> LCV_GetAffineTransform
 *   cv::getRotationMatrix2D      -> LCV_GetRotationMatrix2D
 *   cv::invert                  -> LCV_InvertHomography
 *   cv::perspectiveTransform    -> LCV_TransformPoint / LCV_TransformPoints
 *   cv::warpPerspective         -> LCV_WarpPerspective
 *   cv::warpAffine              -> LCV_WarpAffine
 * 另外提供按相机高度/姿态直接生成俯视图（Bird's-Eye View）的接口：
 *   LCV_BirdseyeHomography / LCV_WarpBirdseye
 *
 * 设计约束（Keil C251）：
 *   - 不使用 stdint.h / long long / 浮点逐像素运算；
 *   - 逐像素映射为 Q16.16 定点 + 每像素一次 32 位除法（部分情况整行只需一次）；
 *   - 不申请堆内存，不使用静态大缓冲区，所有像素缓冲由调用者提供；
 *   - 矩阵求解/相机几何只在初始化时用 float 运算。
 */

/* ------------------------------------------------------------------ */
/* 基本类型（C251 与 32/64 位 Windows 主机的 long 均为 32 位）           */
/* ------------------------------------------------------------------ */
typedef unsigned char  LCV_u8;
typedef unsigned short LCV_u16;
typedef unsigned long  LCV_u32;
typedef signed long    LCV_s32;

/* ------------------------------------------------------------------ */
/* 返回码                                                              */
/* ------------------------------------------------------------------ */
#define LCV_OK             0
#define LCV_ERR_ARG       (-1)   /* 空指针、尺寸/参数非法                  */
#define LCV_ERR_SINGULAR  (-2)   /* 矩阵奇异或退化（求逆/求解失败）        */
#define LCV_ERR_GEOMETRY  (-3)   /* 相机/地面几何不可见（地平线穿过 ROI 等）*/
#define LCV_ERR_FORMAT    (-4)   /* 不支持的图像格式，或 src/dst 格式不一致 */
#define LCV_ERR_RANGE     (-5)   /* 数值超出定点表示范围                   */

/* ------------------------------------------------------------------ */
/* 像素格式                                                            */
/* ------------------------------------------------------------------ */
#define LCV_FMT_GRAY8      0   /* 1 字节/像素：Y                                 */
#define LCV_FMT_RGB565_BE  1   /* 2 字节/像素：高字节在前（OV7670/OV2640 常见）  */
#define LCV_FMT_RGB565_LE  2   /* 2 字节/像素：低字节在前                        */
#define LCV_FMT_RGB888     3   /* 3 字节/像素：R,G,B 顺序                        */

/* 支持的像素数上限（源图宽/高，Q16 坐标能表示的最大整数像素 + 1） */
#define LCV_MAX_IMAGE_DIM  32767

/* ------------------------------------------------------------------ */
/* 插值方式 / 边界模式 / warp 标志                                      */
/* ------------------------------------------------------------------ */
#define LCV_INTER_NEAREST  0    /* 最近邻（四舍六入五成双，与 OpenCV 一致）       */
#define LCV_INTER_LINEAR   1    /* 双线性（Q10 亚像素权重）                       */
#define LCV_INTER_CUBIC    2    /* 双三次（a=-0.75，Q8 权重，与 OpenCV INTER_CUBIC 同类）*/

#define LCV_BORDER_CONSTANT   0 /* 越界采样点使用 border_value 参与加权/填充      */
#define LCV_BORDER_REPLICATE  1 /* 复制边缘像素                                   */
#define LCV_BORDER_REFLECT101 2 /* 镜像边界，不含边缘像素（OpenCV REFLECT_101）   */
#define LCV_BORDER_WRAP       3 /* 周期回绕                                       */
#define LCV_BORDER_REFLECT    4 /* 镜像边界，含边缘像素（OpenCV BORDER_REFLECT）  */

#define LCV_WARP_DEFAULT     0x00UL
#define LCV_WARP_INVERSE_MAP 0x01UL /* M 为“目标像素 -> 源像素”的映射（不需求逆）  */

/* 角度单位换算：角度 -> 弧度 */
#define LCV_DEG2RAD(d) ((float)(d) * 0.017453292519943295f)

/* ------------------------------------------------------------------ */
/* 数据结构                                                            */
/* ------------------------------------------------------------------ */
typedef struct
{
    float x;
    float y;
} LCV_Point2f;

/* 行主序 3x3 矩阵：m[0..2] 第一行，m[3..5] 第二行，m[6..8] 第三行。
 * 齐次坐标约定：[u v w]^T = M * [x y 1]^T，结果点为 (u/w, v/w)。
 * 与 OpenCV 相同：矩阵把“源图像像素坐标”映射到“目标图像像素坐标”。
 * 像素坐标以像素中心为整数坐标，左上角像素中心为 (0,0)。
 */
typedef struct
{
    float m[9];
} LCV_Mat3;

typedef struct
{
    LCV_u8  *pixels;    /* 像素缓冲首地址（调用者分配）                   */
    LCV_u16  width;     /* 图像宽度（像素）                               */
    LCV_u16  height;    /* 图像高度（像素）                               */
    LCV_u32  stride;    /* 每行字节数；填 0 表示 width * 每像素字节数     */
    LCV_u8   format;    /* LCV_FMT_*                                      */
} LCV_Image;

/*
 * 针孔相机模型（与 OpenCV 的 K 矩阵一致）：
 *   x_img = fx * Xc / Zc + cx
 *   y_img = fy * Yc / Zc + cy
 * 相机安装在离地 height 处；世界坐标：X 向右、Y 向前（车头方向）、Z 向上，
 * 地面为 Z=0，相机光心位于 (0,0,height)。高度与地面 ROI 必须用同一单位
 * （例如都用毫米）。fx/fy 单位为像素，可由 焦距(mm)/像元尺寸(mm) 得到。
 *
 * 姿态角（弧度）：
 *   pitch：光轴向下俯仰角，向下为正（0=水平前看，π/2=垂直向下看）；
 *   yaw  ：绕竖直轴（Z）旋转，正值为相机向左转（右手定则，绕 +Z）；
 *   roll ：绕光轴（Zc）旋转，正值为相机绕 +Zc 的右手旋转。
 * 三个角在 yaw->pitch 后的相机基上按上述定义复合，详见 README 的推导。
 */
typedef struct
{
    float fx;
    float fy;
    float cx;
    float cy;
    float height;       /* 相机离地高度（与 ROI 同单位）                  */
    float pitch;        /* 弧度，向下为正                                 */
    float roll;         /* 弧度                                           */
    float yaw;          /* 弧度，向左为正                                 */
} LCV_Camera;

/*
 * 俯视图对应的地面矩形 ROI（世界坐标，单位与 height 相同）：
 *   X ∈ [x_min, x_max]（横向，右为正）
 *   Y ∈ [y_min, y_max]（前向，车头方向为正，要求 y_min < y_max）
 * 输出图像 (out_w x out_h) 的映射：
 *   目标像素 (u,v) 的中心 -> X = x_min + (u+0.5)*(x_max-x_min)/out_w
 *                            Y = y_max - (v+0.5)*(y_max-y_min)/out_h
 * 即图像最上面一行是远处（y_max），最下面一行是近处（y_min）。
 */
typedef struct
{
    float x_min;
    float x_max;
    float y_min;
    float y_max;
} LCV_GroundRoi;

/* ------------------------------------------------------------------ */
/* 单应矩阵 / 仿射变换                                                  */
/* ------------------------------------------------------------------ */

/*
 * 由 4 对点求透视矩阵 H（src -> dst），等价于 cv::getPerspectiveTransform。
 * 点序任意，只要 src[i] 与 dst[i] 对应即可；四点中任意三点不能共线。
 * 求解在内部做 Hartley 归一化 + 部分主元高斯消元（float），返回时 H[8]=1。
 */
LCV_s32 LCV_GetPerspectiveTransform(const LCV_Point2f src[4],
                                    const LCV_Point2f dst[4],
                                    LCV_Mat3 *H);

/*
 * 由 3 对点求仿射矩阵 M（src -> dst），等价于 cv::getAffineTransform。
 * 返回的 M 为 3x3，最后一行固定为 (0,0,1)。
 * 输入含 NaN/Inf 返回 LCV_ERR_ARG；三点共线/重合返回 LCV_ERR_SINGULAR。
 */
LCV_s32 LCV_GetAffineTransform(const LCV_Point2f src[3],
                               const LCV_Point2f dst[3],
                               LCV_Mat3 *M);

/*
 * 生成绕 center 旋转 angle_deg 度并缩放 scale 的仿射矩阵，
 * 等价于 cv::getRotationMatrix2D（angle 正值为逆时针，图像坐标系 y 向下）。
 * center/angle_deg/scale 非有限值（NaN/Inf）返回 LCV_ERR_ARG；scale == 0 返回 LCV_ERR_SINGULAR。
 */
LCV_s32 LCV_GetRotationMatrix2D(const LCV_Point2f *center,
                                float angle_deg,
                                float scale,
                                LCV_Mat3 *M);

/* 求 3x3 齐次矩阵的逆（等价于 cv::invert 对 3x3 的结果）。 */
LCV_s32 LCV_InvertHomography(const LCV_Mat3 *H, LCV_Mat3 *Hinv);

/* 单点透视变换（等价于 cv::perspectiveTransform 单点版本）。 */
LCV_s32 LCV_TransformPoint(const LCV_Mat3 *H,
                           float x, float y,
                           float *x_out, float *y_out);

/* 批量点透视变换（输出可与输入指向同一数组）。 */
LCV_s32 LCV_TransformPoints(const LCV_Mat3 *H,
                            const LCV_Point2f *src,
                            LCV_Point2f *dst,
                            LCV_u16 count);

/* ------------------------------------------------------------------ */
/* 透视 / 仿射 warp                                                    */
/* ------------------------------------------------------------------ */

/*
 * LCV_WarpPerspective —— 等价于 cv::warpPerspective。
 *
 *   src        : 源图（只读）
 *   dst        : 目标图（dst->width/height 决定输出尺寸，dst->format 必须与
 *                src->format 相同；dst->stride 可填 0 表示自动）
 *   M          : 3x3 矩阵。默认（flags不含LCV_WARP_INVERSE_MAP）时 M 把源像素
 *                映射到目标像素（OpenCV 约定）；含 LCV_WARP_INVERSE_MAP 时 M
 *                把目标像素映射到源像素（OpenCV WARP_INVERSE_MAP 约定）。
 *   interpolation : LCV_INTER_NEAREST / LCV_INTER_LINEAR / LCV_INTER_CUBIC
 *   border_mode   : LCV_BORDER_CONSTANT / REPLICATE / REFLECT101 / WRAP / REFLECT
 *                   （不含 OpenCV 的 BORDER_TRANSPARENT：本库始终写满目标图）
 *   border_value  : 常量边界值。GRAY8 取低 8 位；RGB565 取低 16 位（数值按
 *                   RRRRRGGGGGGBBBBB 排列，字节序由 format 决定）；
 *                   RGB888 取低 24 位 0xRRGGBB。
 *   flags         : LCV_WARP_DEFAULT 或 LCV_WARP_INVERSE_MAP
 *
 * 插值语义与 OpenCV 一致：
 *   - 线性/双三次插值时，越界采样点按 border 规则取值后参与加权；
 *   - 最近邻使用“四舍六入五成双”（0.5 取偶）的取整方式；
 *   - 目标图与源图的内存区域不能重叠。
 *   - 目标图在计算前不会被清零；所有像素都会被写入。
 *
 * 说明：本函数 = LCV_WarpPlanInit + LCV_WarpPlanRun，每次调用都会做一次 float 求逆
 * （非 INVERSE_MAP 时）与定点化。参数固定的实时循环请改用 LCV_WarpPlanInit + 每帧
 * LCV_WarpPlanRun，把 float 部分移出逐帧路径（见文件下方的 LCV_WarpPlan）。
 */
LCV_s32 LCV_WarpPerspective(const LCV_Image *src,
                            LCV_Image *dst,
                            const LCV_Mat3 *M,
                            LCV_u8 interpolation,
                            LCV_u8 border_mode,
                            LCV_u32 border_value,
                            LCV_u32 flags);

/*
 * LCV_WarpAffine —— 等价于 cv::warpAffine。
 * M 与 LCV_WarpPerspective 相同（3x3，最后一行应为 (0,0,1)）。
 * 实现复用透视 warp 引擎（仿射是透视的特例）。
 */
LCV_s32 LCV_WarpAffine(const LCV_Image *src,
                       LCV_Image *dst,
                       const LCV_Mat3 *M,
                       LCV_u8 interpolation,
                       LCV_u8 border_mode,
                       LCV_u32 border_value,
                       LCV_u32 flags);

/* ------------------------------------------------------------------ */
/* 预计算 warp 计划（把 float 运算移出逐帧路径）                          */
/* ------------------------------------------------------------------ */

/*
 * LCV_WarpPlan 保存一次 warp 所需的全部“与帧无关”的信息：
 *   - H(目标->源) 求逆、归一化、定点化后的 Q16 系数（a..i）；
 *   - 目标尺寸、像素格式、插值/边界参数（建计划时绑定，运行时不再传）。
 * 初始化时调一次 LCV_WarpPlanInit / LCV_WarpPlanInitBirdseye（允许 float），
 * 之后每帧只调 LCV_WarpPlanRun —— 该函数内没有任何浮点运算、不做矩阵求逆、
 * 不做系数归一化；常见情形（整行 y 不变 + 常量边界）还会走按 插值x格式 特化的
 * 整行快速路径。
 *
 * 约束：
 *   - 计划与 src_w/src_h/dst_w/dst_h/format 绑定，Run 时会校验图像参数，不一致返回 LCV_ERR_ARG
 *     （格式不一致返回 LCV_ERR_FORMAT）；尺寸/格式/相机参数变了必须重建计划；
 *   - 建好后只读，可放在 data/edata，也可多个缓冲共用；不要每帧重建（重建等于退回旧接口）。
 */
typedef struct
{
    LCV_s32 a, b, c;        /* x 分子：a*s + b*t + c，Q16，单位=源像素      */
    LCV_s32 d, e, f;        /* y 分子：d*s + e*t + f，Q16，单位=源像素      */
    LCV_s32 g, h, i;        /* 分母：g*s + h*t + i，Q16（>= 65536）         */
    LCV_u16 src_w;          /* 源图宽度（像素）                              */
    LCV_u16 src_h;          /* 源图高度（像素）                              */
    LCV_u16 dst_w;          /* 目标图宽度（像素）                            */
    LCV_u16 dst_h;          /* 目标图高度（像素）                            */
    LCV_u32 border_value;   /* 常量边界值（已按 format 截断）                */
    LCV_u8  format;         /* LCV_FMT_*，与图像格式绑定                     */
    LCV_u8  interpolation;  /* LCV_INTER_*                                   */
    LCV_u8  border_mode;    /* LCV_BORDER_*                                  */
    LCV_u8  roi_corners_in; /* birdseye：ROI 四角落回源图内的个数 0..4；     */
                            /* 透视计划固定为 0xFF（不适用）                 */
    LCV_u8  reserved[4];
} LCV_WarpPlan;

/*
 * 由 3x3 矩阵建计划，M/flags 语义与 LCV_WarpPerspective 完全相同：
 *   flags 不含 LCV_WARP_INVERSE_MAP：M 为 源->目标，内部求逆一次；
 *   flags 含 LCV_WARP_INVERSE_MAP ：M 直接是 目标->源，不需求逆。
 * 返回码：LCV_ERR_ARG（空指针/尺寸为 0/插值或边界非法/flags 非法）、
 *         LCV_ERR_RANGE（尺寸过大或系数超定点范围）、LCV_ERR_SINGULAR（M 奇异）、
 *         LCV_ERR_GEOMETRY（目标画幅跨过地平线/奇异线）、LCV_ERR_FORMAT（未知格式）。
 */
LCV_s32 LCV_WarpPlanInit(LCV_WarpPlan *plan,
                         LCV_u16 src_w, LCV_u16 src_h,
                         LCV_u16 dst_w, LCV_u16 dst_h,
                         const LCV_Mat3 *M, LCV_u32 flags,
                         LCV_u8 format, LCV_u8 interpolation,
                         LCV_u8 border_mode, LCV_u32 border_value);

/*
 * 由相机参数 + 地面 ROI 建俯视图计划，语义与 LCV_BirdseyeHomography / LCV_WarpBirdseye 相同。
 * 额外统计“ROI 是否都在相机视野内”：把目标图四个角像素 (0,0)、(dst_w-1,0)、(0,dst_h-1)、
 * (dst_w-1,dst_h-1) 映射回源图，落在画幅 [-0.5, w-0.5] x [-0.5, h-0.5] 内的个数写入
 * plan->roi_corners_in（0..4）。=4 表示整个 ROI 都被相机看到；<4 表示 ROI 有角点超出
 * 画面，超出部分会被填成 border 常数（俯视图边缘是无效数据），应调整 ROI 或相机参数。
 * 注意：该字段只是“提示”，返回值仍为 LCV_OK（除非几何本身非法）。
 */
LCV_s32 LCV_WarpPlanInitBirdseye(LCV_WarpPlan *plan,
                                 LCV_u16 src_w, LCV_u16 src_h,
                                 LCV_u16 dst_w, LCV_u16 dst_h,
                                 const LCV_Camera *cam, const LCV_GroundRoi *roi,
                                 LCV_u8 format, LCV_u8 interpolation,
                                 LCV_u8 border_mode, LCV_u32 border_value);

/*
 * 按预计算计划执行一次 warp（逐帧路径，无浮点）。
 * 规则与 LCV_WarpPerspective 相同：src/dst 像素尺寸与格式必须与计划一致，
 * stride 可为 0，src/dst 不得重叠；所有目标像素都会被写入。
 */
LCV_s32 LCV_WarpPlanRun(const LCV_Image *src, LCV_Image *dst, const LCV_WarpPlan *plan);

/* ------------------------------------------------------------------ */
/* 相机几何 -> 俯视图                                                   */
/* ------------------------------------------------------------------ */

/*
 * 根据相机参数与地面 ROI 求“源相机图像 -> 俯视图”的透视矩阵 H，
 * 可直接传给 LCV_WarpPerspective(src, dst, &H, ...) 得到俯视图。
 * out_w/out_h 为俯视图尺寸（决定 H 中目标像素坐标的缩放）。
 *
 * 注意：这是解析几何模型，不含镜头畸变；若安装角/焦距不准，建议改用
 * LCV_GetPerspectiveTransform 做四点标定（见 README）。
 * 若地面 ROI 有任意角落在相机光心后方/地平线上（深度 <= 0），返回
 * LCV_ERR_GEOMETRY。
 */
LCV_s32 LCV_BirdseyeHomography(const LCV_Camera *cam,
                               const LCV_GroundRoi *roi,
                               LCV_u16 out_w,
                               LCV_u16 out_h,
                               LCV_Mat3 *H);

/*
 * 一步到位生成俯视图：按相机参数 + 地面 ROI 计算映射并 warp。
 * 输出尺寸取 dst->width/height，dst->format 必须与 src->format 相同。
 * 内部直接使用“目标像素 -> 源像素”的映射，不需要用户再求逆。
 * 注意：dst 画幅与 ROI 的采样关系由 out_w/out_h 决定，见 LCV_GroundRoi 注释。
 */
LCV_s32 LCV_WarpBirdseye(const LCV_Image *src,
                         LCV_Image *dst,
                         const LCV_Camera *cam,
                         const LCV_GroundRoi *roi,
                         LCV_u8 interpolation,
                         LCV_u8 border_mode,
                         LCV_u32 border_value);

#endif /* LITECV_H */
