/*
 * LiteCV - 透视 / 仿射 warp 引擎
 *
 * 分层结构（优化后）：
 *   1) 初始化（建计划，允许 float）：把 H(目标->源) 求逆、归一化并定点化成 Q16 系数，
 *      一次性存进 LCV_WarpPlan。每帧不再做任何浮点运算（见 LCV_WarpPlanInit*）。
 *   2) 每帧（LCV_WarpPlanRun，纯整数）：逐像素流程
 *      a. 每行：nx/ny/den 对 v 是线性的，用一次查表乘 + 斜坡推进；分母不变时整行只除一次；
 *      b. 目标像素归一化 s=u/W, t=v/H，分母在四角取正并归一到最小值 1/0.95（保证分母 >= 1）；
 *      c. 分子/分母对 u 是线性函数，用“商+余数累加”的定点斜坡推进，误差不随宽度累积；
 *      d. 每像素一次 32 位除法求分母倒数（整行分母不变时整行只除一次），再做 2 次 Q16 乘法；
 *      e. 常见情形（分母与 y 分子都与 u 无关：roll=yaw=0 的俯视图 / 纯缩放平移）
 *         且 border=CONSTANT 时，走“按 插值 x 像素格式 特化”的整行快速路径：
 *         源行指针每行只算一次，逐像素不再有格式 switch / 采样函数调用（见 LCV_DEF_ROW_*）；
 *         其余情形（旋转、一般透视、非 CONSTANT 边界）回退到通用逐像素路径，结果完全一致。
 *
 * 采样、插值、边界语义保持与原实现逐位一致（与 OpenCV 5.x 实测对齐）：
 *   - 双线性时越界采样点按 border 规则取值后参与加权（BORDER_CONSTANT）；
 *   - 最近邻采用 round-half-to-even（0.5 取偶）。
 */

#include "litecv_internal.h"
#include <math.h>

#define LCV_FIX_MAX_VALUE   19000.0f   /* 归一化后系数绝对值上限（像素） */

typedef struct
{
    LCV_s32 val;       /* 当前 Q16 值 */
    LCV_s32 step;      /* 每步整数增量（已带符号，存绝对值） */
    LCV_u16 rem;       /* 每步余数 */
    LCV_u16 div;       /* 除数的绝对值：目标宽度 */
    LCV_u8  neg;       /* 增量为负 */
    LCV_u8  pad;       /* 对齐占位（不使用） */
    LCV_u32 err;       /* 余数累加器（避免逐像素误差累积） */
} LCV_Ramp;

/* 快速整行路径的上下文（一次 Run 内不变；nx/inv/yq 每行更新一次） */
typedef struct
{
    const LCV_u8 *base;   /* 源图首地址                       */
    LCV_u32 stride;       /* 源图每行字节数                   */
    LCV_s32 sstep;        /* x 斜坡每像素整数增量（带符号）    */
    LCV_s32 sinc;         /* 余数进位时的附加增量（+1 或 -1）  */
    LCV_u16 rem;          /* x 斜坡每像素余数增量              */
    LCV_u16 dw;           /* 目标宽度（余数模数）              */
    LCV_u16 sw;           /* 源宽                              */
    LCV_u16 sh;           /* 源高                              */
    LCV_u32 bval;         /* 常量边界值（已按格式截断）        */
    LCV_s32 nx;           /* 本行行首 x 分子（Q16）            */
    LCV_s32 yq;           /* 本行源 y 坐标（Q16）              */
    LCV_u16 inv;          /* 本行分母倒数（Q16）               */
} LCV_FastCtx;

/* 整行处理函数：返回 1 表示已处理，0 表示该行需回退到通用路径 */
typedef LCV_u8 (*LCV_RowProc)(const LCV_FastCtx *c, LCV_u8 *drow);

/* ------------------------------------------------------------------ */
/* 定点小工具                                                          */
/* ------------------------------------------------------------------ */

/* (a(Q16) * b(Q16)) >> 16，b 限定在 [0, 65535]；无 64 位整数 */
static LCV_s32 lcv_mul_q16(LCV_s32 a, LCV_u16 b)
{
    LCV_u32 ua;
    LCV_u32 lo;
    LCV_u32 hi;
    LCV_u32 r;
    LCV_u8 neg;

    if (a < 0)
    {
        neg = 1;
        ua = (LCV_u32)(-a);
    }
    else
    {
        neg = 0;
        ua = (LCV_u32)a;
    }
    lo = (ua & 0xFFFFUL) * (LCV_u32)b;
    hi = (ua >> 16) * (LCV_u32)b;
    r = hi + (lo >> 16);
    if (neg)
    {
        return -(LCV_s32)r;
    }
    return (LCV_s32)r;
}

/* inv = round(2^32 / den)，要求 den >= 65536（归一分母 >= 1.0526 保证） */
static LCV_u16 lcv_recip_q16(LCV_u32 den)
{
    LCV_u32 inv = 0xFFFFFFFFUL / den;
    LCV_u32 rem = 0xFFFFFFFFUL - inv * den;
    LCV_u32 half = den >> 1;

    if (rem >= half)
    {
        inv++;
    }
    if (inv > 65535UL)
    {
        inv = 65535UL;      /* 理论到不了，防御性保护 */
    }
    return (LCV_u16)inv;
}

static LCV_s32 lcv_q16_from_float(float v, LCV_s32 *out)
{
    float q;

    if (!(v == v) || v > LCV_FIX_MAX_VALUE || v < -LCV_FIX_MAX_VALUE)
    {
        return LCV_ERR_RANGE;
    }
    q = v * 65536.0f;
    if (q >= 0.0f)
    {
        *out = (LCV_s32)(q + 0.5f);
    }
    else
    {
        *out = -(LCV_s32)(-q + 0.5f);
    }
    return LCV_OK;
}

static void lcv_ramp_init(LCV_Ramp *r, LCV_s32 val, LCV_s32 delta, LCV_u16 div)
{
    LCV_u32 mag;

    r->val = val;
    r->div = div;
    r->err = 0;
    if (delta < 0)
    {
        r->neg = 1;
        mag = (LCV_u32)(-delta);
    }
    else
    {
        r->neg = 0;
        mag = (LCV_u32)delta;
    }
    r->step = (LCV_s32)(mag / (LCV_u32)div);
    r->rem = (LCV_u16)(mag % (LCV_u32)div);
}

static void lcv_ramp_next(LCV_Ramp *r)
{
    if (r->neg)
    {
        r->val -= r->step;
    }
    else
    {
        r->val += r->step;
    }
    r->err += (LCV_u32)r->rem;
    if (r->err >= (LCV_u32)r->div)
    {
        r->err -= (LCV_u32)r->div;
        if (r->neg)
        {
            r->val -= 1;
        }
        else
        {
            r->val += 1;
        }
    }
}

/* 最近邻取整：四舍六入五成双（与 OpenCV cvRound 对齐） */
static LCV_s32 lcv_round_q16(LCV_s32 v)
{
    LCV_s32 q = v >> 16;                  /* 向下取整（算术右移） */
    LCV_u16 frac = (LCV_u16)(v & 0xFFFF);

    if (frac > 0x8000U || (frac == 0x8000U && (q & 1) != 0))
    {
        q += 1;
    }
    return q;
}

/* ------------------------------------------------------------------ */
/* 边界索引                                                            */
/* ------------------------------------------------------------------ */

static LCV_s32 lcv_border_index(LCV_s32 i, LCV_s32 n, LCV_u8 border)
{
    LCV_s32 period;

    switch (border)
    {
    case LCV_BORDER_REPLICATE:
        if (i < 0)
        {
            return 0;
        }
        if (i >= n)
        {
            return n - 1;
        }
        return i;

    case LCV_BORDER_REFLECT101:
        if (i < 0 || i >= n)
        {
            period = 2 * (n - 1);
            if (period <= 0)
            {
                return 0;
            }
            i = i % period;
            if (i < 0)
            {
                i += period;
            }
            if (i >= n)
            {
                i = period - i;
            }
        }
        return i;

    case LCV_BORDER_REFLECT:
        if (i < 0 || i >= n)
        {
            period = 2 * n;
            i = i % period;
            if (i < 0)
            {
                i += period;
            }
            if (i >= n)
            {
                i = period - 1 - i;
            }
        }
        return i;

    case LCV_BORDER_WRAP:
        if (i < 0 || i >= n)
        {
            i = i % n;
            if (i < 0)
            {
                i += n;
            }
        }
        return i;

    default:   /* CONSTANT 或未知：调用者负责越界判定 */
        return i;
    }
}

/* ------------------------------------------------------------------ */
/* 像素读写（数值均为“规范值”：GRAY8 低 8 位；RGB565 为 565 数值；     */
/* RGB888 为 0xRRGGBB）                                                 */
/* ------------------------------------------------------------------ */

static LCV_u32 lcv_read_px(const LCV_Image *img, LCV_u32 stride, LCV_s32 x, LCV_s32 y)
{
    const LCV_u8 *p = img->pixels + (LCV_u32)y * stride;

    switch (img->format)
    {
    case LCV_FMT_GRAY8:
        return (LCV_u32)p[x];

    case LCV_FMT_RGB565_BE:
        p += (LCV_u32)x * 2UL;
        return ((LCV_u32)p[0] << 8) | (LCV_u32)p[1];

    case LCV_FMT_RGB565_LE:
        p += (LCV_u32)x * 2UL;
        return (LCV_u32)p[0] | ((LCV_u32)p[1] << 8);

    default:   /* LCV_FMT_RGB888 */
        p += (LCV_u32)x * 3UL;
        return ((LCV_u32)p[0] << 16) | ((LCV_u32)p[1] << 8) | (LCV_u32)p[2];
    }
}

static void lcv_write_px(const LCV_Image *dst, LCV_u8 *row, LCV_u32 bpp, LCV_u16 x, LCV_u32 val)
{
    LCV_u8 *p = row + (LCV_u32)x * bpp;

    switch (dst->format)
    {
    case LCV_FMT_GRAY8:
        p[0] = (LCV_u8)val;
        break;

    case LCV_FMT_RGB565_BE:
        p[0] = (LCV_u8)(val >> 8);
        p[1] = (LCV_u8)val;
        break;

    case LCV_FMT_RGB565_LE:
        p[0] = (LCV_u8)val;
        p[1] = (LCV_u8)(val >> 8);
        break;

    default:   /* LCV_FMT_RGB888 */
        p[0] = (LCV_u8)(val >> 16);
        p[1] = (LCV_u8)(val >> 8);
        p[2] = (LCV_u8)val;
        break;
    }
}

static LCV_u32 lcv_fetch_const(const LCV_Image *img, LCV_u32 stride,
                               LCV_s32 x, LCV_s32 y, LCV_u32 bval)
{
    if (x < 0 || y < 0 || x >= (LCV_s32)img->width || y >= (LCV_s32)img->height)
    {
        return bval;
    }
    return lcv_read_px(img, stride, x, y);
}

/* ------------------------------------------------------------------ */
/* 通用采样（回退路径，以及非 CONSTANT 边界 / 旋转透视等情形）           */
/* ------------------------------------------------------------------ */

static LCV_u32 lcv_sample_nearest(const LCV_Image *src, LCV_u32 stride,
                                  LCV_s32 xq, LCV_s32 yq,
                                  LCV_u8 border, LCV_u32 bval)
{
    LCV_s32 xi = lcv_round_q16(xq);
    LCV_s32 yi = lcv_round_q16(yq);

    if (border == LCV_BORDER_CONSTANT)
    {
        if (xi < 0 || yi < 0 || xi >= (LCV_s32)src->width || yi >= (LCV_s32)src->height)
        {
            return bval;
        }
    }
    else
    {
        xi = lcv_border_index(xi, (LCV_s32)src->width, border);
        yi = lcv_border_index(yi, (LCV_s32)src->height, border);
    }
    return lcv_read_px(src, stride, xi, yi);
}

static LCV_u32 lcv_sample_linear(const LCV_Image *src, LCV_u32 stride,
                                 LCV_s32 xq, LCV_s32 yq,
                                 LCV_u8 border, LCV_u32 bval)
{
    LCV_s32 xi = xq >> 16;                     /* floor */
    LCV_s32 yi = yq >> 16;
    LCV_u16 fx = (LCV_u16)((xq >> 6) & 0x3FF); /* Q10 亚像素 */
    LCV_u16 fy = (LCV_u16)((yq >> 6) & 0x3FF);
    LCV_s32 w = (LCV_s32)src->width;
    LCV_s32 h = (LCV_s32)src->height;
    LCV_u32 p00, p01, p10, p11;
    LCV_u32 w00, w01, w10, w11;
    LCV_u32 sum;

    if (border == LCV_BORDER_CONSTANT)
    {
        p00 = lcv_fetch_const(src, stride, xi,     yi,     bval);
        p01 = lcv_fetch_const(src, stride, xi + 1, yi,     bval);
        p10 = lcv_fetch_const(src, stride, xi,     yi + 1, bval);
        p11 = lcv_fetch_const(src, stride, xi + 1, yi + 1, bval);
    }
    else
    {
        LCV_s32 x0 = lcv_border_index(xi,     w, border);
        LCV_s32 x1 = lcv_border_index(xi + 1, w, border);
        LCV_s32 y0 = lcv_border_index(yi,     h, border);
        LCV_s32 y1 = lcv_border_index(yi + 1, h, border);
        p00 = lcv_read_px(src, stride, x0, y0);
        p01 = lcv_read_px(src, stride, x1, y0);
        p10 = lcv_read_px(src, stride, x0, y1);
        p11 = lcv_read_px(src, stride, x1, y1);
    }

    w00 = (LCV_u32)(1024 - fx) * (LCV_u32)(1024 - fy);
    w01 = (LCV_u32)fx * (LCV_u32)(1024 - fy);
    w10 = (LCV_u32)(1024 - fx) * (LCV_u32)fy;
    w11 = (LCV_u32)fx * (LCV_u32)fy;

    switch (src->format)
    {
    case LCV_FMT_GRAY8:
        sum = (p00 & 0xFFUL) * w00 + (p01 & 0xFFUL) * w01
            + (p10 & 0xFFUL) * w10 + (p11 & 0xFFUL) * w11;
        return (sum + (1UL << 19)) >> 20;

    case LCV_FMT_RGB565_BE:
    case LCV_FMT_RGB565_LE:
        {
            LCV_u32 r, g, b;
            r = (p00 >> 11 & 0x1FUL) * w00 + (p01 >> 11 & 0x1FUL) * w01
              + (p10 >> 11 & 0x1FUL) * w10 + (p11 >> 11 & 0x1FUL) * w11;
            g = (p00 >> 5 & 0x3FUL) * w00 + (p01 >> 5 & 0x3FUL) * w01
              + (p10 >> 5 & 0x3FUL) * w10 + (p11 >> 5 & 0x3FUL) * w11;
            b = (p00 & 0x1FUL) * w00 + (p01 & 0x1FUL) * w01
              + (p10 & 0x1FUL) * w10 + (p11 & 0x1FUL) * w11;
            r = (r + (1UL << 19)) >> 20;
            g = (g + (1UL << 19)) >> 20;
            b = (b + (1UL << 19)) >> 20;
            return (r << 11) | (g << 5) | b;
        }

    default:   /* LCV_FMT_RGB888 */
        {
            LCV_u32 r, g, b;
            r = (p00 >> 16 & 0xFFUL) * w00 + (p01 >> 16 & 0xFFUL) * w01
              + (p10 >> 16 & 0xFFUL) * w10 + (p11 >> 16 & 0xFFUL) * w11;
            g = (p00 >> 8 & 0xFFUL) * w00 + (p01 >> 8 & 0xFFUL) * w01
              + (p10 >> 8 & 0xFFUL) * w10 + (p11 >> 8 & 0xFFUL) * w11;
            b = (p00 & 0xFFUL) * w00 + (p01 & 0xFFUL) * w01
              + (p10 & 0xFFUL) * w10 + (p11 & 0xFFUL) * w11;
            r = (r + (1UL << 19)) >> 20;
            g = (g + (1UL << 19)) >> 20;
            b = (b + (1UL << 19)) >> 20;
            return (r << 16) | (g << 8) | b;
        }
    }
}

/* ------------------------------------------------------------------ */
/* 双三次插值（a = -0.75，32 级亚像素，Q8 权重）                        */
/* 权重表由 cubic(s) 计算并四舍五入：                                    */
/*   |x|<=1: (a+2)|x|^3 - (a+3)|x|^2 + 1                               */
/*   1<|x|<2: a|x|^3 - 5a|x|^2 + 8a|x| - 4a                            */
/* 每行 32 个表项对应 taps = xi-1, xi, xi+1, xi+2                      */
/* ------------------------------------------------------------------ */
static const int lcv_cubic_tab_0[32] = {
       0,   -6,  -11,  -15,  -18,  -21,  -24,  -26,  -27,  -28,  -28,  -28,  -28,  -27,  -27,  -25,
     -24,  -22,  -21,  -19,  -17,  -15,  -13,  -11,   -9,   -7,   -5,   -4,   -3,   -2,   -1,    0
};
static const int lcv_cubic_tab_1[32] = {
     256,  255,  254,  251,  248,  243,  238,  232,  225,  218,  210,  201,  192,  182,  173,  162,
     152,  141,  131,  120,  109,   98,   88,   77,   67,   57,   47,   38,   29,   21,   13,    6
};
static const int lcv_cubic_tab_2[32] = {
       0,    6,   13,   21,   29,   38,   47,   57,   67,   77,   88,   98,  109,  120,  131,  141,
     152,  162,  173,  182,  192,  201,  210,  218,  225,  232,  238,  243,  248,  251,  254,  255
};
static const int lcv_cubic_tab_3[32] = {
       0,    0,   -1,   -2,   -3,   -4,   -5,   -7,   -9,  -11,  -13,  -15,  -17,  -19,  -21,  -22,
     -24,  -25,  -27,  -27,  -28,  -28,  -28,  -28,  -27,  -26,  -24,  -21,  -18,  -15,  -11,   -6
};

static LCV_u32 lcv_sample_cubic(const LCV_Image *src, LCV_u32 stride,
                                LCV_s32 xq, LCV_s32 yq,
                                LCV_u8 border, LCV_u32 bval)
{
    LCV_s32 xi = xq >> 16;
    LCV_s32 yi = yq >> 16;
    LCV_u8 fx = (LCV_u8)((xq >> 11) & 31);
    LCV_u8 fy = (LCV_u8)((yq >> 11) & 31);
    LCV_s32 wx[4], wy[4];
    LCV_u32 p[4][4];
    LCV_u8 i, j;

    wx[0] = lcv_cubic_tab_0[fx]; wx[1] = lcv_cubic_tab_1[fx];
    wx[2] = lcv_cubic_tab_2[fx]; wx[3] = lcv_cubic_tab_3[fx];
    wy[0] = lcv_cubic_tab_0[fy]; wy[1] = lcv_cubic_tab_1[fy];
    wy[2] = lcv_cubic_tab_2[fy]; wy[3] = lcv_cubic_tab_3[fy];

    if (border == LCV_BORDER_CONSTANT)
    {
        for (j = 0; j < 4; j++)
        {
            for (i = 0; i < 4; i++)
            {
                p[j][i] = lcv_fetch_const(src, stride, xi - 1 + (LCV_s32)i, yi - 1 + (LCV_s32)j, bval);
            }
        }
    }
    else
    {
        LCV_s32 xs[4], ys[4];
        for (i = 0; i < 4; i++)
        {
            xs[i] = lcv_border_index(xi - 1 + (LCV_s32)i, (LCV_s32)src->width, border);
            ys[i] = lcv_border_index(yi - 1 + (LCV_s32)i, (LCV_s32)src->height, border);
        }
        for (j = 0; j < 4; j++)
        {
            for (i = 0; i < 4; i++)
            {
                p[j][i] = lcv_read_px(src, stride, xs[i], ys[j]);
            }
        }
    }

    switch (src->format)
    {
    case LCV_FMT_GRAY8:
        {
            LCV_s32 sum = 0;
            LCV_s32 v;
            for (j = 0; j < 4; j++)
            {
                for (i = 0; i < 4; i++)
                {
                    sum += (LCV_s32)(p[j][i] & 0xFFUL) * (wx[i] * wy[j]);
                }
            }
            v = (sum + 32768L) >> 16;
            if (v < 0) v = 0;
            if (v > 255) v = 255;
            return (LCV_u32)v;
        }

    case LCV_FMT_RGB565_BE:
    case LCV_FMT_RGB565_LE:
        {
            LCV_s32 sr = 0, sg = 0, sb = 0;
            LCV_s32 w;
            for (j = 0; j < 4; j++)
            {
                for (i = 0; i < 4; i++)
                {
                    w = wx[i] * wy[j];
                    sr += (LCV_s32)((p[j][i] >> 11) & 0x1FUL) * w;
                    sg += (LCV_s32)((p[j][i] >> 5) & 0x3FUL) * w;
                    sb += (LCV_s32)(p[j][i] & 0x1FUL) * w;
                }
            }
            sr = (sr + 32768L) >> 16; sg = (sg + 32768L) >> 16; sb = (sb + 32768L) >> 16;
            if (sr < 0) sr = 0;
            if (sr > 31) sr = 31;
            if (sg < 0) sg = 0;
            if (sg > 63) sg = 63;
            if (sb < 0) sb = 0;
            if (sb > 31) sb = 31;
            return ((LCV_u32)sr << 11) | ((LCV_u32)sg << 5) | (LCV_u32)sb;
        }

    default:   /* LCV_FMT_RGB888 */
        {
            LCV_s32 sr = 0, sg = 0, sb = 0;
            LCV_s32 w;
            for (j = 0; j < 4; j++)
            {
                for (i = 0; i < 4; i++)
                {
                    w = wx[i] * wy[j];
                    sr += (LCV_s32)((p[j][i] >> 16) & 0xFFUL) * w;
                    sg += (LCV_s32)((p[j][i] >> 8) & 0xFFUL) * w;
                    sb += (LCV_s32)(p[j][i] & 0xFFUL) * w;
                }
            }
            sr = (sr + 32768L) >> 16; sg = (sg + 32768L) >> 16; sb = (sb + 32768L) >> 16;
            if (sr < 0) sr = 0;
            if (sr > 255) sr = 255;
            if (sg < 0) sg = 0;
            if (sg > 255) sg = 255;
            if (sb < 0) sb = 0;
            if (sb > 255) sb = 255;
            return ((LCV_u32)sr << 16) | ((LCV_u32)sg << 8) | (LCV_u32)sb;
        }
    }
}

static LCV_u32 lcv_sample_any(const LCV_Image *src, LCV_u32 stride,
                              LCV_s32 xq, LCV_s32 yq,
                              LCV_u8 interp, LCV_u8 border, LCV_u32 bval)
{
    if (interp == LCV_INTER_NEAREST)
    {
        return lcv_sample_nearest(src, stride, xq, yq, border, bval);
    }
    if (interp == LCV_INTER_LINEAR)
    {
        return lcv_sample_linear(src, stride, xq, yq, border, bval);
    }
    return lcv_sample_cubic(src, stride, xq, yq, border, bval);
}

/* ------------------------------------------------------------------ */
/* 建计划：把 H(目标->源) 归一化、定点化成 Q16 系数                      */
/* ------------------------------------------------------------------ */

static LCV_s32 lcv_prepare_warp(const LCV_Mat3 *hm, LCV_u16 dst_w, LCV_u16 dst_h,
                                LCV_WarpPlan *plan)
{
    float a0, b0, c0, d0, e0, f0, g0, h0, i0;
    float a, b, c, d, e, f, g, h, i;
    float sgn, scale, dmin, dmax, v;
    LCV_u8 k;

    /* 目标像素归一化：s = u/dst_w, t = v/dst_h */
    a0 = hm->m[0] * (float)dst_w; b0 = hm->m[1] * (float)dst_h; c0 = hm->m[2];
    d0 = hm->m[3] * (float)dst_w; e0 = hm->m[4] * (float)dst_h; f0 = hm->m[5];
    g0 = hm->m[6] * (float)dst_w; h0 = hm->m[7] * (float)dst_h; i0 = hm->m[8];
    if (!(a0 == a0) || !(b0 == b0) || !(c0 == c0) || !(d0 == d0) || !(e0 == e0) || !(f0 == f0)
        || !(g0 == g0) || !(h0 == h0) || !(i0 == i0))
    {
        return LCV_ERR_SINGULAR;
    }

    /* 分母在目标图像的四个角：s,t ∈ {0,1}。分母是线性的 */
    dmin = i0;
    dmax = i0;
    v = i0 + g0;
    if (v < dmin) dmin = v;
    if (v > dmax) dmax = v;
    v = i0 + h0;
    if (v < dmin) dmin = v;
    if (v > dmax) dmax = v;
    v = i0 + g0 + h0;
    if (v < dmin) dmin = v;
    if (v > dmax) dmax = v;

    if (dmin > 0.0f)
    {
        sgn = 1.0f;
    }
    else if (dmax < 0.0f)
    {
        sgn = -1.0f;
        v = dmin;       /* 取负后最小值来自原最大值 */
        dmin = -dmax;
        dmax = -v;
    }
    else
    {
        /* 目标画幅跨过地平线/奇异线，逐像素分母会过零，无法定点化 */
        return LCV_ERR_GEOMETRY;
    }
    if (!(dmin > 1.0e-6f))
    {
        return LCV_ERR_GEOMETRY;
    }

    /* 归一到 dmin*0.95，保证归一分母最小值 >= 1/0.95 = 1.0526，
     * Q16 下分母 >= 69000，倒数字长落在 u16 范围内 */
    scale = (dmin * 0.95f);
    scale = (sgn > 0.0f) ? scale : -scale;
    a = a0 / scale; b = b0 / scale; c = c0 / scale;
    d = d0 / scale; e = e0 / scale; f = f0 / scale;
    g = g0 / scale; h = h0 / scale; i = i0 / scale;

    /* 数值范围检查：分子/分母所有角的组合都不超过限度 */
    if (!(fabs((double)a) + fabs((double)b) + fabs((double)c) <= LCV_FIX_MAX_VALUE) ||
        !(fabs((double)d) + fabs((double)e) + fabs((double)f) <= LCV_FIX_MAX_VALUE) ||
        !(fabs((double)g) + fabs((double)h) + fabs((double)i) <= LCV_FIX_MAX_VALUE))
    {
        return LCV_ERR_RANGE;
    }
    if (!(i > 0.0f) || !((i + (g < 0.0f ? g : 0.0f) + (h < 0.0f ? h : 0.0f)) > 0.99f))
    {
        return LCV_ERR_GEOMETRY;
    }

    {
        LCV_s32 q[9];
        LCV_s32 *dst[9];
        dst[0] = &plan->a; dst[1] = &plan->b; dst[2] = &plan->c;
        dst[3] = &plan->d; dst[4] = &plan->e; dst[5] = &plan->f;
        dst[6] = &plan->g; dst[7] = &plan->h; dst[8] = &plan->i;
        for (k = 0; k < 9; k++)
        {
            float vv;
            switch (k)
            {
            case 0: vv = a; break;
            case 1: vv = b; break;
            case 2: vv = c; break;
            case 3: vv = d; break;
            case 4: vv = e; break;
            case 5: vv = f; break;
            case 6: vv = g; break;
            case 7: vv = h; break;
            default: vv = i; break;
            }
            if (lcv_q16_from_float(vv, &q[k]) != LCV_OK)
            {
                return LCV_ERR_RANGE;
            }
            *dst[k] = q[k];
        }
    }

    /* 定点化后再次核对分母最小值与分子范围（防止舍入误差） */
    {
        LCV_s32 d00 = plan->i;
        LCV_s32 d10 = plan->i + plan->g;
        LCV_s32 d01 = plan->i + plan->h;
        LCV_s32 d11 = plan->i + plan->g + plan->h;
        LCV_s32 dminf = d00;
        if (d10 < dminf) dminf = d10;
        if (d01 < dminf) dminf = d01;
        if (d11 < dminf) dminf = d11;
        if (dminf < 65536L)
        {
            return LCV_ERR_RANGE;
        }
    }
    return LCV_OK;
}

/* ------------------------------------------------------------------ */
/* 快速整行路径：按 插值 x 像素格式 特化的逐像素循环                     */
/* 仅用于 border=CONSTANT 且 g==0 && d==0（整行 y 不变）的情形；         */
/* 逐像素结果与通用路径 lcv_sample_* 逐位一致。                          */
/* ------------------------------------------------------------------ */

/* 像素读写宏：r/d 为行内字节指针，x 为像素列号，v 为“规范值” */
#define LCV_RD_GRAY8(r, x)      ((LCV_u32)(r)[(x)])
#define LCV_ST_GRAY8(d, v)      ((d)[0] = (LCV_u8)(v))

#define LCV_RD_565BE(r, x)      (((LCV_u32)(r)[(x) * 2] << 8) | (LCV_u32)(r)[(x) * 2 + 1])
#define LCV_ST_565BE(d, v)      ((d)[0] = (LCV_u8)((v) >> 8), (d)[1] = (LCV_u8)(v))
#define LCV_RD_565LE(r, x)      ((LCV_u32)(r)[(x) * 2] | ((LCV_u32)(r)[(x) * 2 + 1] << 8))
#define LCV_ST_565LE(d, v)      ((d)[0] = (LCV_u8)(v), (d)[1] = (LCV_u8)((v) >> 8))
#define LCV_RD_888(r, x)        ((((LCV_u32)(r)[(x) * 3] << 16) | ((LCV_u32)(r)[(x) * 3 + 1] << 8)) | (LCV_u32)(r)[(x) * 3 + 2])
#define LCV_ST_888(d, v)        ((d)[0] = (LCV_u8)((v) >> 16), (d)[1] = (LCV_u8)((v) >> 8), (d)[2] = (LCV_u8)(v))

/* 565 / 888 的分通道提取与打包宏 */
#define LCV_CR_565(p)           (((p) >> 11) & 0x1FUL)
#define LCV_CG_565(p)           (((p) >> 5) & 0x3FUL)
#define LCV_CB_565(p)           ((p) & 0x1FUL)
#define LCV_PK_565(r, g, b)     (((r) << 11) | ((g) << 5) | (b))

#define LCV_CR_888(p)           (((p) >> 16) & 0xFFUL)
#define LCV_CG_888(p)           (((p) >> 8) & 0xFFUL)
#define LCV_CB_888(p)           ((p) & 0xFFUL)
#define LCV_PK_888(r, g, b)     (((r) << 16) | ((g) << 8) | (b))

/* 双线性-单通道（GRAY8） */
#define LCV_DEF_ROW_LINEAR1(NAME, RD, ST, BPP)                                     \
static LCV_u8 NAME(const LCV_FastCtx *c, LCV_u8 *drow)                             \
{                                                                                  \
    LCV_s32 yi = c->yq >> 16;                                                         \
    LCV_u32 fy = (LCV_u32)((c->yq >> 6) & 0x3FF);                                  \
    LCV_u32 ky0 = 1024UL - fy;                                                     \
    LCV_u32 ky1 = fy;                                                              \
    LCV_s32 lim = (LCV_s32)c->sw - 2;                                              \
    LCV_u32 wlim = (LCV_u32)c->sw;                                                 \
    LCV_s32 val = c->nx;                                                              \
    LCV_u32 err = 0UL;                                                             \
    LCV_u16 rem = c->rem;                                                          \
    LCV_u16 dw = c->dw;                                                            \
    LCV_u32 bval = c->bval;                                                        \
    const LCV_u8 *r0;                                                              \
    const LCV_u8 *r1;                                                              \
    LCV_u8 *dp = drow;                                                             \
    LCV_u16 u;                                                                     \
                                                                                   \
    if (c->sh < 2u || (LCV_u32)yi > (LCV_u32)((LCV_s32)c->sh - 2))                 \
    {                                                                              \
        return 0u;                                                                 \
    }                                                                              \
    r0 = c->base + (LCV_u32)yi * c->stride;                                        \
    r1 = r0 + c->stride;                                                           \
                                                                                   \
    for (u = 0; u < dw; u++)                                                       \
    {                                                                              \
        LCV_s32 xq = lcv_mul_q16(val, c->inv);                                        \
        LCV_s32 xi = xq >> 16;                                                     \
        LCV_u32 fx = (LCV_u32)((xq >> 6) & 0x3FF);                                 \
        LCV_u32 p00, p01, p10, p11;                                                \
        LCV_u32 w00, w01, w10, w11;                                                \
        LCV_u32 sum;                                                               \
                                                                                   \
        if (xi >= 0 && xi <= lim)                                                  \
        {                                                                          \
            p00 = RD(r0, xi);     p01 = RD(r0, xi + 1);                            \
            p10 = RD(r1, xi);     p11 = RD(r1, xi + 1);                            \
        }                                                                          \
        else                                                                       \
        {                                                                          \
            LCV_s32 x1 = xi + 1;                                                   \
            p00 = ((LCV_u32)xi < wlim) ? RD(r0, xi) : bval;                        \
            p01 = ((LCV_u32)x1 < wlim) ? RD(r0, x1) : bval;                        \
            p10 = ((LCV_u32)xi < wlim) ? RD(r1, xi) : bval;                        \
            p11 = ((LCV_u32)x1 < wlim) ? RD(r1, x1) : bval;                        \
        }                                                                          \
        w00 = (1024UL - fx) * ky0;                                                 \
        w01 = fx * ky0;                                                            \
        w10 = (1024UL - fx) * ky1;                                                 \
        w11 = fx * ky1;                                                            \
        sum = p00 * w00 + p01 * w01 + p10 * w10 + p11 * w11;                       \
        ST(dp, (sum + (1UL << 19)) >> 20);                                         \
        dp += BPP;                                                                 \
        val += c->sstep;                                                           \
        err += rem;                                                                \
        if (err >= (LCV_u32)dw)                                                    \
        {                                                                          \
            err -= (LCV_u32)dw;                                                    \
            val += c->sinc;                                                        \
        }                                                                          \
    }                                                                              \
    return 1u;                                                                     \
}

/* 双线性-三通道（RGB565 / RGB888，CR/CG/CB/PK 为分通道与打包宏） */
#define LCV_DEF_ROW_LINEAR3(NAME, RD, ST, BPP, CR, CG, CB, PK)                     \
static LCV_u8 NAME(const LCV_FastCtx *c, LCV_u8 *drow)                             \
{                                                                                  \
    LCV_s32 yi = c->yq >> 16;                                                         \
    LCV_u32 fy = (LCV_u32)((c->yq >> 6) & 0x3FF);                                  \
    LCV_u32 ky0 = 1024UL - fy;                                                     \
    LCV_u32 ky1 = fy;                                                              \
    LCV_s32 lim = (LCV_s32)c->sw - 2;                                              \
    LCV_u32 wlim = (LCV_u32)c->sw;                                                 \
    LCV_s32 val = c->nx;                                                              \
    LCV_u32 err = 0UL;                                                             \
    LCV_u16 rem = c->rem;                                                          \
    LCV_u16 dw = c->dw;                                                            \
    LCV_u32 bval = c->bval;                                                        \
    const LCV_u8 *r0;                                                              \
    const LCV_u8 *r1;                                                              \
    LCV_u8 *dp = drow;                                                             \
    LCV_u16 u;                                                                     \
                                                                                   \
    if (c->sh < 2u || (LCV_u32)yi > (LCV_u32)((LCV_s32)c->sh - 2))                 \
    {                                                                              \
        return 0u;                                                                 \
    }                                                                              \
    r0 = c->base + (LCV_u32)yi * c->stride;                                        \
    r1 = r0 + c->stride;                                                           \
                                                                                   \
    for (u = 0; u < dw; u++)                                                       \
    {                                                                              \
        LCV_s32 xq = lcv_mul_q16(val, c->inv);                                        \
        LCV_s32 xi = xq >> 16;                                                     \
        LCV_u32 fx = (LCV_u32)((xq >> 6) & 0x3FF);                                 \
        LCV_u32 p00, p01, p10, p11;                                                \
        LCV_u32 w00, w01, w10, w11;                                                \
        LCV_u32 cr, cg, cb;                                                        \
                                                                                   \
        if (xi >= 0 && xi <= lim)                                                  \
        {                                                                          \
            p00 = RD(r0, xi);     p01 = RD(r0, xi + 1);                            \
            p10 = RD(r1, xi);     p11 = RD(r1, xi + 1);                            \
        }                                                                          \
        else                                                                       \
        {                                                                          \
            LCV_s32 x1 = xi + 1;                                                   \
            p00 = ((LCV_u32)xi < wlim) ? RD(r0, xi) : bval;                        \
            p01 = ((LCV_u32)x1 < wlim) ? RD(r0, x1) : bval;                        \
            p10 = ((LCV_u32)xi < wlim) ? RD(r1, xi) : bval;                        \
            p11 = ((LCV_u32)x1 < wlim) ? RD(r1, x1) : bval;                        \
        }                                                                          \
        w00 = (1024UL - fx) * ky0;                                                 \
        w01 = fx * ky0;                                                            \
        w10 = (1024UL - fx) * ky1;                                                 \
        w11 = fx * ky1;                                                            \
        cr = (CR(p00) * w00 + CR(p01) * w01 + CR(p10) * w10 + CR(p11) * w11         \
              + (1UL << 19)) >> 20;                                                \
        cg = (CG(p00) * w00 + CG(p01) * w01 + CG(p10) * w10 + CG(p11) * w11         \
              + (1UL << 19)) >> 20;                                                \
        cb = (CB(p00) * w00 + CB(p01) * w01 + CB(p10) * w10 + CB(p11) * w11         \
              + (1UL << 19)) >> 20;                                                \
        ST(dp, PK(cr, cg, cb));                                                    \
        dp += BPP;                                                                 \
        val += c->sstep;                                                           \
        err += rem;                                                                \
        if (err >= (LCV_u32)dw)                                                    \
        {                                                                          \
            err -= (LCV_u32)dw;                                                    \
            val += c->sinc;                                                        \
        }                                                                          \
    }                                                                              \
    return 1u;                                                                     \
}

/* 最近邻（任意格式）：四舍六入五成双取整在循环内展开，避免逐像素函数调用 */
#define LCV_DEF_ROW_NEAREST(NAME, RD, ST, BPP)                                     \
static LCV_u8 NAME(const LCV_FastCtx *c, LCV_u8 *drow)                             \
{                                                                                  \
    LCV_s32 yi = lcv_round_q16(c->yq);                                                \
    const LCV_u8 *r;                                                               \
    LCV_s32 val = c->nx;                                                              \
    LCV_u32 err = 0UL;                                                             \
    LCV_u16 rem = c->rem;                                                          \
    LCV_u16 dw = c->dw;                                                            \
    LCV_u32 sw = (LCV_u32)c->sw;                                                   \
    LCV_u32 bval = c->bval;                                                        \
    LCV_u8 *dp = drow;                                                             \
    LCV_u16 u;                                                                     \
                                                                                   \
    if ((LCV_u32)yi >= (LCV_u32)c->sh)                                             \
    {                                                                              \
        return 0u;                                                                 \
    }                                                                              \
    r = c->base + (LCV_u32)yi * c->stride;                                         \
                                                                                   \
    for (u = 0; u < dw; u++)                                                       \
    {                                                                              \
        LCV_s32 xq = lcv_mul_q16(val, c->inv);                                        \
        LCV_s32 q = xq >> 16;                                                      \
        LCV_u32 fr = (LCV_u32)xq & 0xFFFFUL;                                       \
                                                                                   \
        if (fr > 0x8000UL || (fr == 0x8000UL && (q & 1) != 0))                     \
        {                                                                          \
            q += 1;                                                                \
        }                                                                          \
        if ((LCV_u32)q < sw)                                                       \
        {                                                                          \
            ST(dp, RD(r, q));                                                      \
        }                                                                          \
        else                                                                       \
        {                                                                          \
            ST(dp, bval);                                                          \
        }                                                                          \
        dp += BPP;                                                                 \
        val += c->sstep;                                                           \
        err += rem;                                                                \
        if (err >= (LCV_u32)dw)                                                    \
        {                                                                          \
            err -= (LCV_u32)dw;                                                    \
            val += c->sinc;                                                        \
        }                                                                          \
    }                                                                              \
    return 1u;                                                                     \
}

/* 双三次-单通道（GRAY8）：4x4 tap，整行 y 的 4 行权重与行指针只算一次 */
#define LCV_DEF_ROW_CUBIC1(NAME, RD, ST, BPP)                                      \
static LCV_u8 NAME(const LCV_FastCtx *c, LCV_u8 *drow)                             \
{                                                                                  \
    LCV_s32 yi = c->yq >> 16;                                                         \
    LCV_u8 fy = (LCV_u8)((c->yq >> 11) & 31);                                      \
    LCV_s32 wy0 = lcv_cubic_tab_0[fy];                                             \
    LCV_s32 wy1 = lcv_cubic_tab_1[fy];                                             \
    LCV_s32 wy2 = lcv_cubic_tab_2[fy];                                             \
    LCV_s32 wy3 = lcv_cubic_tab_3[fy];                                             \
    LCV_s32 lim = (LCV_s32)c->sw - 3;                                              \
    LCV_u32 wlim = (LCV_u32)c->sw;                                                 \
    const LCV_u8 *r0;                                                              \
    const LCV_u8 *r1;                                                              \
    const LCV_u8 *r2;                                                              \
    const LCV_u8 *r3;                                                              \
    LCV_s32 val = c->nx;                                                              \
    LCV_u32 err = 0UL;                                                             \
    LCV_u16 rem = c->rem;                                                          \
    LCV_u16 dw = c->dw;                                                            \
    LCV_u32 bval = c->bval;                                                        \
    LCV_u8 *dp = drow;                                                             \
    LCV_u16 u;                                                                     \
                                                                                   \
    if (c->sh < 4u || (LCV_u32)yi < 1UL || (LCV_u32)yi > (LCV_u32)((LCV_s32)c->sh - 3)) \
    {                                                                              \
        return 0u;                                                                 \
    }                                                                              \
    r0 = c->base + (LCV_u32)(yi - 1) * c->stride;                                  \
    r1 = r0 + c->stride;                                                           \
    r2 = r1 + c->stride;                                                           \
    r3 = r2 + c->stride;                                                           \
                                                                                   \
    for (u = 0; u < dw; u++)                                                       \
    {                                                                              \
        LCV_s32 xq = lcv_mul_q16(val, c->inv);                                        \
        LCV_s32 xi = xq >> 16;                                                     \
        LCV_u8 fx = (LCV_u8)((xq >> 11) & 31);                                     \
        LCV_s32 wx0 = lcv_cubic_tab_0[fx];                                         \
        LCV_s32 wx1 = lcv_cubic_tab_1[fx];                                         \
        LCV_s32 wx2 = lcv_cubic_tab_2[fx];                                         \
        LCV_s32 wx3 = lcv_cubic_tab_3[fx];                                         \
        LCV_u32 q00, q01, q02, q03, q10, q11, q12, q13;                            \
        LCV_u32 q20, q21, q22, q23, q30, q31, q32, q33;                            \
        LCV_s32 s0, s1, s2, s3, sum, v;                                            \
                                                                                   \
        if (xi >= 1 && xi <= lim)                                                  \
        {                                                                          \
            LCV_s32 x0 = xi - 1;                                                   \
            q00 = RD(r0, x0);     q01 = RD(r0, x0 + 1);                            \
            q02 = RD(r0, x0 + 2); q03 = RD(r0, x0 + 3);                            \
            q10 = RD(r1, x0);     q11 = RD(r1, x0 + 1);                            \
            q12 = RD(r1, x0 + 2); q13 = RD(r1, x0 + 3);                            \
            q20 = RD(r2, x0);     q21 = RD(r2, x0 + 1);                            \
            q22 = RD(r2, x0 + 2); q23 = RD(r2, x0 + 3);                            \
            q30 = RD(r3, x0);     q31 = RD(r3, x0 + 1);                            \
            q32 = RD(r3, x0 + 2); q33 = RD(r3, x0 + 3);                            \
        }                                                                          \
        else                                                                       \
        {                                                                          \
            LCV_s32 x0 = xi - 1;                                                   \
            q00 = ((LCV_u32)x0 < wlim)        ? RD(r0, x0)     : bval;             \
            q01 = ((LCV_u32)(x0 + 1) < wlim)  ? RD(r0, x0 + 1) : bval;             \
            q02 = ((LCV_u32)(x0 + 2) < wlim)  ? RD(r0, x0 + 2) : bval;             \
            q03 = ((LCV_u32)(x0 + 3) < wlim)  ? RD(r0, x0 + 3) : bval;             \
            q10 = ((LCV_u32)x0 < wlim)        ? RD(r1, x0)     : bval;             \
            q11 = ((LCV_u32)(x0 + 1) < wlim)  ? RD(r1, x0 + 1) : bval;             \
            q12 = ((LCV_u32)(x0 + 2) < wlim)  ? RD(r1, x0 + 2) : bval;             \
            q13 = ((LCV_u32)(x0 + 3) < wlim)  ? RD(r1, x0 + 3) : bval;             \
            q20 = ((LCV_u32)x0 < wlim)        ? RD(r2, x0)     : bval;             \
            q21 = ((LCV_u32)(x0 + 1) < wlim)  ? RD(r2, x0 + 1) : bval;             \
            q22 = ((LCV_u32)(x0 + 2) < wlim)  ? RD(r2, x0 + 2) : bval;             \
            q23 = ((LCV_u32)(x0 + 3) < wlim)  ? RD(r2, x0 + 3) : bval;             \
            q30 = ((LCV_u32)x0 < wlim)        ? RD(r3, x0)     : bval;             \
            q31 = ((LCV_u32)(x0 + 1) < wlim)  ? RD(r3, x0 + 1) : bval;             \
            q32 = ((LCV_u32)(x0 + 2) < wlim)  ? RD(r3, x0 + 2) : bval;             \
            q33 = ((LCV_u32)(x0 + 3) < wlim)  ? RD(r3, x0 + 3) : bval;             \
        }                                                                          \
        s0 = (LCV_s32)q00 * wx0 + (LCV_s32)q01 * wx1                               \
           + (LCV_s32)q02 * wx2 + (LCV_s32)q03 * wx3;                              \
        s1 = (LCV_s32)q10 * wx0 + (LCV_s32)q11 * wx1                               \
           + (LCV_s32)q12 * wx2 + (LCV_s32)q13 * wx3;                              \
        s2 = (LCV_s32)q20 * wx0 + (LCV_s32)q21 * wx1                               \
           + (LCV_s32)q22 * wx2 + (LCV_s32)q23 * wx3;                              \
        s3 = (LCV_s32)q30 * wx0 + (LCV_s32)q31 * wx1                               \
           + (LCV_s32)q32 * wx2 + (LCV_s32)q33 * wx3;                              \
        sum = s0 * wy0 + s1 * wy1 + s2 * wy2 + s3 * wy3;                           \
        v = (sum + 32768L) >> 16;                                                  \
        if (v < 0) v = 0;                                                          \
        if (v > 255) v = 255;                                                      \
        ST(dp, v);                                                                 \
        dp += BPP;                                                                 \
        val += c->sstep;                                                           \
        err += rem;                                                                \
        if (err >= (LCV_u32)dw)                                                    \
        {                                                                          \
            err -= (LCV_u32)dw;                                                    \
            val += c->sinc;                                                        \
        }                                                                          \
    }                                                                              \
    return 1u;                                                                     \
}

/* 实例化：4 种像素格式 x 3 种插值中实现特化的部分（cubic 仅 GRAY8） */
LCV_DEF_ROW_LINEAR1(lcv_row_gray8_linear, LCV_RD_GRAY8, LCV_ST_GRAY8, 1u)
LCV_DEF_ROW_LINEAR3(lcv_row_565be_linear, LCV_RD_565BE, LCV_ST_565BE, 2u,
                    LCV_CR_565, LCV_CG_565, LCV_CB_565, LCV_PK_565)
LCV_DEF_ROW_LINEAR3(lcv_row_565le_linear, LCV_RD_565LE, LCV_ST_565LE, 2u,
                    LCV_CR_565, LCV_CG_565, LCV_CB_565, LCV_PK_565)
LCV_DEF_ROW_LINEAR3(lcv_row_888_linear, LCV_RD_888, LCV_ST_888, 3u,
                    LCV_CR_888, LCV_CG_888, LCV_CB_888, LCV_PK_888)

LCV_DEF_ROW_NEAREST(lcv_row_gray8_nearest, LCV_RD_GRAY8, LCV_ST_GRAY8, 1u)
LCV_DEF_ROW_NEAREST(lcv_row_565be_nearest, LCV_RD_565BE, LCV_ST_565BE, 2u)
LCV_DEF_ROW_NEAREST(lcv_row_565le_nearest, LCV_RD_565LE, LCV_ST_565LE, 2u)
LCV_DEF_ROW_NEAREST(lcv_row_888_nearest, LCV_RD_888, LCV_ST_888, 3u)

LCV_DEF_ROW_CUBIC1(lcv_row_gray8_cubic, LCV_RD_GRAY8, LCV_ST_GRAY8, 1u)

/* 选择快速整行处理函数；没有特化实现时返回空指针（走通用路径） */
static LCV_RowProc lcv_select_row_proc(LCV_u8 interpolation, LCV_u8 format)
{
    if (interpolation == LCV_INTER_NEAREST)
    {
        switch (format)
        {
        case LCV_FMT_GRAY8:     return lcv_row_gray8_nearest;
        case LCV_FMT_RGB565_BE: return lcv_row_565be_nearest;
        case LCV_FMT_RGB565_LE: return lcv_row_565le_nearest;
        default:                return lcv_row_888_nearest;
        }
    }
    if (interpolation == LCV_INTER_LINEAR)
    {
        switch (format)
        {
        case LCV_FMT_GRAY8:     return lcv_row_gray8_linear;
        case LCV_FMT_RGB565_BE: return lcv_row_565be_linear;
        case LCV_FMT_RGB565_LE: return lcv_row_565le_linear;
        default:                return lcv_row_888_linear;
        }
    }
    if (format == LCV_FMT_GRAY8)
    {
        return lcv_row_gray8_cubic;
    }
    return (LCV_RowProc)0;
}

static void lcv_fast_ctx_init(LCV_FastCtx *c, const LCV_WarpPlan *p,
                              const LCV_Image *src, LCV_u32 src_stride)
{
    LCV_u32 mag;

    c->base = src->pixels;
    c->stride = src_stride;
    c->sw = p->src_w;
    c->sh = p->src_h;
    c->dw = p->dst_w;
    c->bval = p->border_value;
    if (p->a < 0)
    {
        mag = (LCV_u32)(-p->a);
        c->sinc = -1;
    }
    else
    {
        mag = (LCV_u32)p->a;
        c->sinc = 1;
    }
    /* 与 lcv_ramp_init 完全相同的商/余数分解，只是把带符号步长预先算好 */
    c->sstep = (LCV_s32)(mag / (LCV_u32)p->dst_w);
    c->rem = (LCV_u16)(mag % (LCV_u32)p->dst_w);
    c->sstep *= c->sinc;
}

/* 通用单行（g==0 && d==0 但不满足快速路径条件时）：逐像素调用 lcv_sample_any */
static void lcv_row_generic(const LCV_Image *src, LCV_Image *dst,
                            LCV_u32 src_stride, LCV_u8 *drow, LCV_u8 bpp,
                            const LCV_WarpPlan *p, LCV_s32 nx, LCV_u16 inv, LCV_s32 yq)
{
    LCV_Ramp rx;
    LCV_u16 u;

    lcv_ramp_init(&rx, nx, p->a, p->dst_w);
    for (u = 0; u < p->dst_w; u++)
    {
        LCV_s32 xq = lcv_mul_q16(rx.val, inv);
        LCV_u32 pv = lcv_sample_any(src, src_stride, xq, yq,
                                    p->interpolation, p->border_mode, p->border_value);
        lcv_write_px(dst, drow, bpp, u, pv);
        lcv_ramp_next(&rx);
    }
}

/* ------------------------------------------------------------------ */
/* 行/像素扫描（每帧路径）                                              */
/* ------------------------------------------------------------------ */

static LCV_s32 lcv_warp_run(const LCV_WarpPlan *p,
                            const LCV_Image *src, LCV_Image *dst,
                            LCV_u32 src_stride, LCV_u32 dst_stride, LCV_u8 bpp)
{
    LCV_u16 u, v;
    LCV_u16 dw = p->dst_w;
    LCV_u16 dh = p->dst_h;
    LCV_u8 *drow;
    LCV_Ramp rx, ry, rd;
    LCV_s32 nx, ny, den;
    LCV_u32 tq;
    LCV_FastCtx fc;
    LCV_RowProc proc = (LCV_RowProc)0;

    if (p->border_mode == LCV_BORDER_CONSTANT && p->g == 0 && p->d == 0)
    {
        proc = lcv_select_row_proc(p->interpolation, p->format);
        if (proc != (LCV_RowProc)0)
        {
            lcv_fast_ctx_init(&fc, p, src, src_stride);
        }
    }

    for (v = 0; v < dh; v++)
    {
        /* t = v/dh 的 Q16 表示 */
        tq = ((LCV_u32)v << 16) / (LCV_u32)dh;
        nx = lcv_mul_q16(p->b, (LCV_u16)tq) + p->c;
        ny = lcv_mul_q16(p->e, (LCV_u16)tq) + p->f;
        den = lcv_mul_q16(p->h, (LCV_u16)tq) + p->i;

        lcv_ramp_init(&rx, nx, p->a, dw);
        drow = dst->pixels + (LCV_u32)v * dst_stride;

        if (p->g == 0)
        {
            /* 整行分母不变：整行只做一次除法 */
            LCV_u16 inv = lcv_recip_q16((LCV_u32)den);

            if (p->d == 0)
            {
                /* y 也整行不变（常见：roll=yaw=0 的俯视图）：先试快速整行路径 */
                LCV_s32 yq = lcv_mul_q16(ny, inv);
                if (proc != (LCV_RowProc)0)
                {
                    fc.nx = nx;
                    fc.inv = inv;
                    fc.yq = yq;
                    if (proc(&fc, drow) != 0u)
                    {
                        continue;
                    }
                }
                lcv_row_generic(src, dst, src_stride, drow, bpp, p, nx, inv, yq);
            }
            else
            {
                lcv_ramp_init(&ry, ny, p->d, dw);
                for (u = 0; u < dw; u++)
                {
                    LCV_s32 xq = lcv_mul_q16(rx.val, inv);
                    LCV_s32 yq = lcv_mul_q16(ry.val, inv);
                    LCV_u32 pv = lcv_sample_any(src, src_stride, xq, yq,
                                                p->interpolation, p->border_mode, p->border_value);
                    lcv_write_px(dst, drow, bpp, u, pv);
                    lcv_ramp_next(&rx);
                    lcv_ramp_next(&ry);
                }
            }
        }
        else
        {
            /* 一般透视：分母逐像素变化，每像素一次 32 位除法 */
            lcv_ramp_init(&ry, ny, p->d, dw);
            lcv_ramp_init(&rd, den, p->g, dw);
            for (u = 0; u < dw; u++)
            {
                LCV_u16 inv = lcv_recip_q16((LCV_u32)rd.val);
                LCV_s32 xq = lcv_mul_q16(rx.val, inv);
                LCV_s32 yq = lcv_mul_q16(ry.val, inv);
                LCV_u32 pv = lcv_sample_any(src, src_stride, xq, yq,
                                            p->interpolation, p->border_mode, p->border_value);
                lcv_write_px(dst, drow, bpp, u, pv);
                lcv_ramp_next(&rx);
                lcv_ramp_next(&ry);
                lcv_ramp_next(&rd);
            }
        }
    }
    return LCV_OK;
}

/* ------------------------------------------------------------------ */
/* 计划初始化                                                          */
/* ------------------------------------------------------------------ */

static LCV_s32 lcv_plan_check(LCV_u16 src_w, LCV_u16 src_h,
                              LCV_u16 dst_w, LCV_u16 dst_h,
                              LCV_u8 format, LCV_u8 interpolation, LCV_u8 border_mode)
{
    if (src_w == 0 || src_h == 0 || dst_w == 0 || dst_h == 0)
    {
        return LCV_ERR_ARG;
    }
    if (src_w > LCV_MAX_IMAGE_DIM || src_h > LCV_MAX_IMAGE_DIM
        || dst_w > LCV_MAX_IMAGE_DIM || dst_h > LCV_MAX_IMAGE_DIM)
    {
        return LCV_ERR_RANGE;
    }
    if (interpolation != LCV_INTER_NEAREST && interpolation != LCV_INTER_LINEAR
        && interpolation != LCV_INTER_CUBIC)
    {
        return LCV_ERR_ARG;
    }
    if (border_mode != LCV_BORDER_CONSTANT && border_mode != LCV_BORDER_REPLICATE
        && border_mode != LCV_BORDER_REFLECT101 && border_mode != LCV_BORDER_WRAP
        && border_mode != LCV_BORDER_REFLECT)
    {
        return LCV_ERR_ARG;
    }
    if (lcv_pixel_bytes(format) == 0u)
    {
        return LCV_ERR_FORMAT;
    }
    return LCV_OK;
}

/* 把 h_dst2src 定点化并填满计划里除 roi_corners_in 外的全部字段 */
static LCV_s32 lcv_plan_fill(LCV_WarpPlan *plan, const LCV_Mat3 *h_dst2src,
                             LCV_u16 src_w, LCV_u16 src_h,
                             LCV_u16 dst_w, LCV_u16 dst_h,
                             LCV_u8 format, LCV_u8 interpolation,
                             LCV_u8 border_mode, LCV_u32 border_value)
{
    LCV_s32 ret;

    ret = lcv_prepare_warp(h_dst2src, dst_w, dst_h, plan);
    if (ret != LCV_OK)
    {
        return ret;
    }
    plan->src_w = src_w;
    plan->src_h = src_h;
    plan->dst_w = dst_w;
    plan->dst_h = dst_h;
    plan->format = format;
    plan->interpolation = interpolation;
    plan->border_mode = border_mode;
    plan->roi_corners_in = 0xFFu;

    switch (format)
    {
    case LCV_FMT_GRAY8:
        border_value &= 0xFFUL;
        break;
    case LCV_FMT_RGB565_BE:
    case LCV_FMT_RGB565_LE:
        border_value &= 0xFFFFUL;
        break;
    default:
        border_value &= 0xFFFFFFUL;
        break;
    }
    plan->border_value = border_value;
    return LCV_OK;
}

/* 统计俯视图四个角像素映射回源图后仍然落在源图画幅内的个数（0..4） */
static LCV_u8 lcv_count_roi_corners(const LCV_Mat3 *hb,
                                    LCV_u16 src_w, LCV_u16 src_h,
                                    LCV_u16 dst_w, LCV_u16 dst_h)
{
    LCV_u16 us[4];
    LCV_u16 vs[4];
    LCV_u8 i;
    LCV_u8 n = 0u;
    float xmax = (float)src_w - 0.5f;
    float ymax = (float)src_h - 0.5f;

    us[0] = 0u;          vs[0] = 0u;
    us[1] = dst_w - 1u;  vs[1] = 0u;
    us[2] = 0u;          vs[2] = dst_h - 1u;
    us[3] = dst_w - 1u;  vs[3] = dst_h - 1u;
    for (i = 0; i < 4u; i++)
    {
        float fx, fy;
        if (LCV_TransformPoint(hb, (float)us[i], (float)vs[i], &fx, &fy) == LCV_OK)
        {
            if (fx >= -0.5f && fx <= xmax && fy >= -0.5f && fy <= ymax)
            {
                n++;
            }
        }
    }
    return n;
}

LCV_s32 LCV_WarpPlanInit(LCV_WarpPlan *plan,
                         LCV_u16 src_w, LCV_u16 src_h,
                         LCV_u16 dst_w, LCV_u16 dst_h,
                         const LCV_Mat3 *M, LCV_u32 flags,
                         LCV_u8 format, LCV_u8 interpolation,
                         LCV_u8 border_mode, LCV_u32 border_value)
{
    LCV_Mat3 hb;
    LCV_s32 ret;

    if (plan == (LCV_WarpPlan *)0 || M == (const LCV_Mat3 *)0)
    {
        return LCV_ERR_ARG;
    }
    if ((flags & ~LCV_WARP_INVERSE_MAP) != 0UL)
    {
        return LCV_ERR_ARG;
    }
    ret = lcv_plan_check(src_w, src_h, dst_w, dst_h, format, interpolation, border_mode);
    if (ret != LCV_OK)
    {
        return ret;
    }
    if ((flags & LCV_WARP_INVERSE_MAP) != 0UL)
    {
        hb = *M;
    }
    else
    {
        ret = LCV_InvertHomography(M, &hb);
        if (ret != LCV_OK)
        {
            return ret;
        }
    }
    return lcv_plan_fill(plan, &hb, src_w, src_h, dst_w, dst_h,
                         format, interpolation, border_mode, border_value);
}

LCV_s32 LCV_WarpPlanInitBirdseye(LCV_WarpPlan *plan,
                                 LCV_u16 src_w, LCV_u16 src_h,
                                 LCV_u16 dst_w, LCV_u16 dst_h,
                                 const LCV_Camera *cam, const LCV_GroundRoi *roi,
                                 LCV_u8 format, LCV_u8 interpolation,
                                 LCV_u8 border_mode, LCV_u32 border_value)
{
    LCV_Mat3 hb;
    LCV_s32 ret;

    if (plan == (LCV_WarpPlan *)0 || cam == (const LCV_Camera *)0
        || roi == (const LCV_GroundRoi *)0)
    {
        return LCV_ERR_ARG;
    }
    ret = lcv_plan_check(src_w, src_h, dst_w, dst_h, format, interpolation, border_mode);
    if (ret != LCV_OK)
    {
        return ret;
    }
    ret = lcv_birdseye_backward(cam, roi, dst_w, dst_h, &hb);
    if (ret != LCV_OK)
    {
        return ret;
    }
    ret = lcv_plan_fill(plan, &hb, src_w, src_h, dst_w, dst_h,
                        format, interpolation, border_mode, border_value);
    if (ret != LCV_OK)
    {
        return ret;
    }
    plan->roi_corners_in = lcv_count_roi_corners(&hb, src_w, src_h, dst_w, dst_h);
    return LCV_OK;
}

/* ------------------------------------------------------------------ */
/* 每帧执行 + 公共接口                                                  */
/* ------------------------------------------------------------------ */

LCV_s32 LCV_WarpPlanRun(const LCV_Image *src, LCV_Image *dst, const LCV_WarpPlan *plan)
{
    LCV_u8 bpp;
    LCV_u32 src_stride;
    LCV_u32 dst_stride;
    const LCV_u8 *sb;
    const LCV_u8 *se;
    const LCV_u8 *db;
    const LCV_u8 *de;

    if (src == (const LCV_Image *)0 || dst == (LCV_Image *)0 || plan == (const LCV_WarpPlan *)0)
    {
        return LCV_ERR_ARG;
    }
    if (src->pixels == (LCV_u8 *)0 || dst->pixels == (LCV_u8 *)0)
    {
        return LCV_ERR_ARG;
    }
    /* 计划与图像尺寸/格式必须一致，防止拿错计划写错缓冲 */
    if (src->width != plan->src_w || src->height != plan->src_h
        || dst->width != plan->dst_w || dst->height != plan->dst_h)
    {
        return LCV_ERR_ARG;
    }
    if (src->format != plan->format || dst->format != plan->format)
    {
        return LCV_ERR_FORMAT;
    }

    bpp = lcv_pixel_bytes(plan->format);
    if (bpp == 0u)
    {
        /* 防御未初始化/被破坏的计划（正常由 Init 写入合法格式） */
        return LCV_ERR_FORMAT;
    }
    src_stride = src->stride ? src->stride : ((LCV_u32)src->width * (LCV_u32)bpp);
    dst_stride = dst->stride ? dst->stride : ((LCV_u32)dst->width * (LCV_u32)bpp);
    if (src_stride < (LCV_u32)src->width * (LCV_u32)bpp
        || dst_stride < (LCV_u32)dst->width * (LCV_u32)bpp)
    {
        return LCV_ERR_ARG;
    }

    /* 不允许 src/dst 重叠（OpenCV warp 也不支持 in-place） */
    sb = src->pixels;
    se = sb + (LCV_u32)src->height * src_stride;
    db = dst->pixels;
    de = db + (LCV_u32)dst->height * dst_stride;
    if (db < se && sb < de)
    {
        return LCV_ERR_ARG;
    }

    return lcv_warp_run(plan, src, dst, src_stride, dst_stride, bpp);
}

LCV_s32 LCV_WarpPerspective(const LCV_Image *src,
                            LCV_Image *dst,
                            const LCV_Mat3 *M,
                            LCV_u8 interpolation,
                            LCV_u8 border_mode,
                            LCV_u32 border_value,
                            LCV_u32 flags)
{
    LCV_WarpPlan plan;
    LCV_s32 ret;

    if (src == (const LCV_Image *)0 || dst == (LCV_Image *)0 || M == (const LCV_Mat3 *)0)
    {
        return LCV_ERR_ARG;
    }
    ret = LCV_WarpPlanInit(&plan, src->width, src->height, dst->width, dst->height,
                           M, flags, src->format, interpolation, border_mode, border_value);
    if (ret != LCV_OK)
    {
        return ret;
    }
    return LCV_WarpPlanRun(src, dst, &plan);
}

LCV_s32 LCV_WarpAffine(const LCV_Image *src,
                       LCV_Image *dst,
                       const LCV_Mat3 *M,
                       LCV_u8 interpolation,
                       LCV_u8 border_mode,
                       LCV_u32 border_value,
                       LCV_u32 flags)
{
    /* 仿射是透视的特例，直接复用同一引擎 */
    return LCV_WarpPerspective(src, dst, M, interpolation, border_mode, border_value, flags);
}

LCV_s32 LCV_WarpBirdseye(const LCV_Image *src,
                         LCV_Image *dst,
                         const LCV_Camera *cam,
                         const LCV_GroundRoi *roi,
                         LCV_u8 interpolation,
                         LCV_u8 border_mode,
                         LCV_u32 border_value)
{
    LCV_WarpPlan plan;
    LCV_s32 ret;

    if (src == (const LCV_Image *)0 || dst == (LCV_Image *)0)
    {
        return LCV_ERR_ARG;
    }
    ret = LCV_WarpPlanInitBirdseye(&plan, src->width, src->height, dst->width, dst->height,
                                   cam, roi, src->format, interpolation, border_mode, border_value);
    if (ret != LCV_OK)
    {
        return ret;
    }
    return LCV_WarpPlanRun(src, dst, &plan);
}
