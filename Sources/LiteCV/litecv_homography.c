/*
 * LiteCV - 单应矩阵 / 仿射矩阵 / 相机几何 -> 俯视图矩阵
 *
 * 本文件只在初始化阶段使用 float 运算，不参与逐像素循环。
 */
#include "litecv_internal.h"
#include <math.h>

#ifndef LCV_PI_F
#define LCV_PI_F 3.14159265358979323846f
#endif
#define LCV_SQRT2_F 1.4142135623730951f

/* ------------------------------------------------------------------ */
/* 内部小工具                                                          */
/* ------------------------------------------------------------------ */

LCV_u8 lcv_pixel_bytes(LCV_u8 format)
{
    switch (format)
    {
    case LCV_FMT_GRAY8:     return 1;
    case LCV_FMT_RGB565_BE:
    case LCV_FMT_RGB565_LE: return 2;
    case LCV_FMT_RGB888:    return 3;
    default:                return 0;
    }
}

LCV_s32 lcv_mat3_mul(const LCV_Mat3 *a, const LCV_Mat3 *b, LCV_Mat3 *out)
{
    LCV_Mat3 r;
    LCV_u8 i, j;

    if (a == (const LCV_Mat3 *)0 || b == (const LCV_Mat3 *)0 || out == (LCV_Mat3 *)0)
    {
        return LCV_ERR_ARG;
    }
    for (i = 0; i < 3; i++)
    {
        for (j = 0; j < 3; j++)
        {
            r.m[i * 3 + j] = a->m[i * 3 + 0] * b->m[0 + j]
                           + a->m[i * 3 + 1] * b->m[3 + j]
                           + a->m[i * 3 + 2] * b->m[6 + j];
        }
    }
    *out = r;
    return LCV_OK;
}

/* 把非零矩阵按比例归一化：优先令 m[8] = 1，否则按最大元素归一化 */
static LCV_s32 lcv_h_normalize(LCV_Mat3 *m)
{
    float maxabs = 0.0f;
    float s;
    float v;
    LCV_u8 i;

    for (i = 0; i < 9; i++)
    {
        v = (float)fabs((double)m->m[i]);
        if (!(v == v))
        {
            return LCV_ERR_SINGULAR;
        }
        if (v > maxabs)
        {
            maxabs = v;
        }
    }
    if (!(maxabs > 0.0f))
    {
        return LCV_ERR_SINGULAR;
    }
    if ((float)fabs((double)m->m[8]) > 1.0e-6f * maxabs)
    {
        s = m->m[8];
    }
    else
    {
        s = maxabs;
    }
    for (i = 0; i < 9; i++)
    {
        m->m[i] /= s;
    }
    return LCV_OK;
}

static LCV_s32 lcv_finite2(float x, float y)
{
    if (x != x || y != y)
    {
        return 0;
    }
    if (x > 3.0e38f || x < -3.0e38f || y > 3.0e38f || y < -3.0e38f)
    {
        return 0;
    }
    return 1;
}

/* ------------------------------------------------------------------ */
/* 3x3 求逆                                                            */
/* ------------------------------------------------------------------ */

LCV_s32 LCV_InvertHomography(const LCV_Mat3 *H, LCV_Mat3 *Hinv)
{
    /* 3x3 增广矩阵 [H | I] 部分主元高斯-约当消元。
     * 用“主元相对于矩阵最大元素”的阈值判断奇异，
     * 不用 det 绝对值（含大平移量的合法矩阵 det 很小、但条件数并不差）。 */
    float a[3][6];
    float maxv = 0.0f;
    float pivot;
    LCV_u8 row, col, piv, k;
    LCV_Mat3 r;

    if (H == (const LCV_Mat3 *)0 || Hinv == (LCV_Mat3 *)0)
    {
        return LCV_ERR_ARG;
    }
    for (row = 0; row < 3; row++)
    {
        for (col = 0; col < 3; col++)
        {
            float v = H->m[row * 3 + col];
            float av = (float)fabs((double)v);
            if (!(v == v))
            {
                return LCV_ERR_SINGULAR;
            }
            if (av > maxv)
            {
                maxv = av;
            }
            a[row][col] = v;
            a[row][col + 3] = (row == col) ? 1.0f : 0.0f;
        }
    }
    if (!(maxv > 0.0f))
    {
        return LCV_ERR_SINGULAR;
    }

    for (col = 0; col < 3; col++)
    {
        piv = col;
        pivot = (float)fabs((double)a[col][col]);
        for (row = (LCV_u8)(col + 1); row < 3; row++)
        {
            float v = (float)fabs((double)a[row][col]);
            if (v > pivot)
            {
                pivot = v;
                piv = row;
            }
        }
        if (!(pivot > 1.0e-7f * maxv))
        {
            return LCV_ERR_SINGULAR;
        }
        if (piv != col)
        {
            for (k = 0; k < 6; k++)
            {
                float t = a[col][k];
                a[col][k] = a[piv][k];
                a[piv][k] = t;
            }
        }
        pivot = a[col][col];
        for (k = 0; k < 6; k++)
        {
            a[col][k] /= pivot;
        }
        for (row = 0; row < 3; row++)
        {
            float f;
            if (row == col)
            {
                continue;
            }
            f = a[row][col];
            if (f == 0.0f)
            {
                continue;
            }
            for (k = 0; k < 6; k++)
            {
                a[row][k] -= f * a[col][k];
            }
        }
    }

    for (row = 0; row < 3; row++)
    {
        for (col = 0; col < 3; col++)
        {
            float v = a[row][col + 3];
            if (!(v == v))
            {
                return LCV_ERR_SINGULAR;
            }
            r.m[row * 3 + col] = v;
        }
    }
    *Hinv = r;
    return LCV_OK;
}

/* ------------------------------------------------------------------ */
/* getPerspectiveTransform                                             */
/* ------------------------------------------------------------------ */

/* Hartley 归一化：p -> q，q = T * p，使点集质心在原点、平均距离为 sqrt(2) */
static LCV_s32 lcv_norm_points(const LCV_Point2f *p, LCV_u8 n,
                               LCV_Point2f *q, float T[9])
{
    float cx = 0.0f, cy = 0.0f, mean_d = 0.0f, s, dx, dy;
    LCV_u8 i;

    for (i = 0; i < n; i++)
    {
        if (!lcv_finite2(p[i].x, p[i].y))
        {
            return LCV_ERR_ARG;
        }
        cx += p[i].x;
        cy += p[i].y;
    }
    cx /= (float)n;
    cy /= (float)n;
    for (i = 0; i < n; i++)
    {
        dx = p[i].x - cx;
        dy = p[i].y - cy;
        mean_d += (float)sqrt((double)(dx * dx + dy * dy));
    }
    mean_d /= (float)n;
    if (!(mean_d > 1.0e-9f))
    {
        return LCV_ERR_SINGULAR;
    }
    s = LCV_SQRT2_F / mean_d;
    T[0] = s;    T[1] = 0.0f; T[2] = -s * cx;
    T[3] = 0.0f; T[4] = s;    T[5] = -s * cy;
    T[6] = 0.0f; T[7] = 0.0f; T[8] = 1.0f;

    for (i = 0; i < n; i++)
    {
        q[i].x = s * (p[i].x - cx);
        q[i].y = s * (p[i].y - cy);
    }
    return LCV_OK;
}

/* 8 阶增广矩阵高斯-约当消元（部分主元） */
static LCV_s32 lcv_solve8(float a[8][9])
{
    LCV_u8 col, row, i, piv;
    float maxv, v, f, inv;

    for (col = 0; col < 8; col++)
    {
        piv = col;
        maxv = (float)fabs((double)a[col][col]);
        for (row = col + 1; row < 8; row++)
        {
            v = (float)fabs((double)a[row][col]);
            if (v > maxv)
            {
                maxv = v;
                piv = row;
            }
        }
        if (!(maxv > 1.0e-9f))
        {
            return LCV_ERR_SINGULAR;
        }
        if (piv != col)
        {
            for (i = col; i <= 8; i++)
            {
                f = a[col][i];
                a[col][i] = a[piv][i];
                a[piv][i] = f;
            }
        }
        inv = 1.0f / a[col][col];
        for (i = col; i <= 8; i++)
        {
            a[col][i] *= inv;
        }
        for (row = 0; row < 8; row++)
        {
            if (row == col)
            {
                continue;
            }
            f = a[row][col];
            if (f == 0.0f)
            {
                continue;
            }
            for (i = col; i <= 8; i++)
            {
                a[row][i] -= f * a[col][i];
            }
        }
    }
    return LCV_OK;
}

LCV_s32 LCV_GetPerspectiveTransform(const LCV_Point2f src[4],
                                    const LCV_Point2f dst[4],
                                    LCV_Mat3 *H)
{
    LCV_Point2f sn[4], dn[4];
    float Ts[9], Td[9];
    float a[8][9];
    LCV_Mat3 hp, td_inv, ts, tmp, r;
    float cx, cy, s;
    LCV_u8 i, r0, c0;
    LCV_s32 ret;

    if (src == (const LCV_Point2f *)0 || dst == (const LCV_Point2f *)0 || H == (LCV_Mat3 *)0)
    {
        return LCV_ERR_ARG;
    }

    ret = lcv_norm_points(src, 4, sn, Ts);
    if (ret != LCV_OK)
    {
        return ret;
    }
    ret = lcv_norm_points(dst, 4, dn, Td);
    if (ret != LCV_OK)
    {
        return ret;
    }

    for (r0 = 0; r0 < 8; r0++)
    {
        for (c0 = 0; c0 < 9; c0++)
        {
            a[r0][c0] = 0.0f;
        }
    }
    for (i = 0; i < 4; i++)
    {
        float x = sn[i].x, y = sn[i].y;
        float u = dn[i].x, v = dn[i].y;
        LCV_u8 r_even = (LCV_u8)(2 * i);
        LCV_u8 r_odd = (LCV_u8)(2 * i + 1);

        a[r_even][0] = x; a[r_even][1] = y; a[r_even][2] = 1.0f;
        a[r_even][6] = -x * u; a[r_even][7] = -y * u; a[r_even][8] = u;

        a[r_odd][3] = x; a[r_odd][4] = y; a[r_odd][5] = 1.0f;
        a[r_odd][6] = -x * v; a[r_odd][7] = -y * v; a[r_odd][8] = v;
    }

    ret = lcv_solve8(a);
    if (ret != LCV_OK)
    {
        return ret;
    }

    hp.m[0] = a[0][8]; hp.m[1] = a[1][8]; hp.m[2] = a[2][8];
    hp.m[3] = a[3][8]; hp.m[4] = a[4][8]; hp.m[5] = a[5][8];
    hp.m[6] = a[6][8]; hp.m[7] = a[7][8]; hp.m[8] = 1.0f;

    /* Tdst 的逆：Td = [s 0 -s*cx; 0 s -s*cy; 0 0 1] */
    s = Td[0];
    if (!(s > 0.0f))
    {
        return LCV_ERR_SINGULAR;
    }
    cx = -Td[2] / s;
    cy = -Td[5] / s;
    td_inv.m[0] = 1.0f / s; td_inv.m[1] = 0.0f;     td_inv.m[2] = cx;
    td_inv.m[3] = 0.0f;     td_inv.m[4] = 1.0f / s; td_inv.m[5] = cy;
    td_inv.m[6] = 0.0f;     td_inv.m[7] = 0.0f;     td_inv.m[8] = 1.0f;

    ts.m[0] = Ts[0]; ts.m[1] = Ts[1]; ts.m[2] = Ts[2];
    ts.m[3] = Ts[3]; ts.m[4] = Ts[4]; ts.m[5] = Ts[5];
    ts.m[6] = Ts[6]; ts.m[7] = Ts[7]; ts.m[8] = Ts[8];

    /* H = Tdst^-1 * H' * Tsrc */
    lcv_mat3_mul(&hp, &ts, &tmp);
    lcv_mat3_mul(&td_inv, &tmp, &r);

    ret = lcv_h_normalize(&r);
    if (ret != LCV_OK)
    {
        return ret;
    }
    *H = r;
    return LCV_OK;
}

/* ------------------------------------------------------------------ */
/* getAffineTransform / getRotationMatrix2D                            */
/* ------------------------------------------------------------------ */

LCV_s32 LCV_GetAffineTransform(const LCV_Point2f src[3],
                               const LCV_Point2f dst[3],
                               LCV_Mat3 *M)
{
    float x0, y0, x1, y1, x2, y2;
    float u0, v0, u1, v1, u2, v2;
    float den, a, b, c, d, e, f;

    if (src == (const LCV_Point2f *)0 || dst == (const LCV_Point2f *)0 || M == (LCV_Mat3 *)0)
    {
        return LCV_ERR_ARG;
    }
    x0 = src[0].x; y0 = src[0].y;
    x1 = src[1].x; y1 = src[1].y;
    x2 = src[2].x; y2 = src[2].y;
    u0 = dst[0].x; v0 = dst[0].y;
    u1 = dst[1].x; v1 = dst[1].y;
    u2 = dst[2].x; v2 = dst[2].y;

    /* 输入校验：任何一点含 NaN/Inf 都直接拒绝，避免把 NaN 写进矩阵后延迟暴露 */
    if (!lcv_finite2(x0, y0) || !lcv_finite2(x1, y1) || !lcv_finite2(x2, y2)
        || !lcv_finite2(u0, v0) || !lcv_finite2(u1, v1) || !lcv_finite2(u2, v2))
    {
        return LCV_ERR_ARG;
    }

    den = x0 * (y1 - y2) + x1 * (y2 - y0) + x2 * (y0 - y1);
    if (!(den == den) || (float)fabs((double)den) < 1.0e-12f)
    {
        return LCV_ERR_SINGULAR;
    }

    a = (u0 * (y1 - y2) + u1 * (y2 - y0) + u2 * (y0 - y1)) / den;
    b = (u0 * (x2 - x1) + u1 * (x0 - x2) + u2 * (x1 - x0)) / den;
    c = (u0 * (x1 * y2 - x2 * y1) + u1 * (x2 * y0 - x0 * y2) + u2 * (x0 * y1 - x1 * y0)) / den;
    d = (v0 * (y1 - y2) + v1 * (y2 - y0) + v2 * (y0 - y1)) / den;
    e = (v0 * (x2 - x1) + v1 * (x0 - x2) + v2 * (x1 - x0)) / den;
    f = (v0 * (x1 * y2 - x2 * y1) + v1 * (x2 * y0 - x0 * y2) + v2 * (x0 * y1 - x1 * y0)) / den;

    M->m[0] = a; M->m[1] = b; M->m[2] = c;
    M->m[3] = d; M->m[4] = e; M->m[5] = f;
    M->m[6] = 0.0f; M->m[7] = 0.0f; M->m[8] = 1.0f;
    return LCV_OK;
}

LCV_s32 LCV_GetRotationMatrix2D(const LCV_Point2f *center,
                                float angle_deg,
                                float scale,
                                LCV_Mat3 *M)
{
    float rad, ca, sa, alpha, beta, cx, cy;

    if (center == (const LCV_Point2f *)0 || M == (LCV_Mat3 *)0)
    {
        return LCV_ERR_ARG;
    }
    /* 入参校验：NaN/Inf 一律拒绝；scale == 0 得到奇异矩阵 */
    if (!lcv_finite2(center->x, center->y) || !lcv_finite2(angle_deg, scale))
    {
        return LCV_ERR_ARG;
    }
    if (scale == 0.0f)
    {
        return LCV_ERR_SINGULAR;
    }
    rad = angle_deg * (LCV_PI_F / 180.0f);
    ca = (float)cos((double)rad);
    sa = (float)sin((double)rad);
    alpha = scale * ca;
    beta = scale * sa;
    cx = center->x;
    cy = center->y;

    M->m[0] = alpha; M->m[1] = beta;  M->m[2] = (1.0f - alpha) * cx - beta * cy;
    M->m[3] = -beta; M->m[4] = alpha; M->m[5] = beta * cx + (1.0f - alpha) * cy;
    M->m[6] = 0.0f;  M->m[7] = 0.0f;  M->m[8] = 1.0f;
    return LCV_OK;
}

/* ------------------------------------------------------------------ */
/* 点变换                                                              */
/* ------------------------------------------------------------------ */

LCV_s32 LCV_TransformPoint(const LCV_Mat3 *H,
                           float x, float y,
                           float *x_out, float *y_out)
{
    float u, v, w;

    if (H == (const LCV_Mat3 *)0 || x_out == (float *)0 || y_out == (float *)0)
    {
        return LCV_ERR_ARG;
    }
    if (!lcv_finite2(x, y))
    {
        return LCV_ERR_ARG;
    }
    u = H->m[0] * x + H->m[1] * y + H->m[2];
    v = H->m[3] * x + H->m[4] * y + H->m[5];
    w = H->m[6] * x + H->m[7] * y + H->m[8];
    /* u/v 也要查：只有 m[0..5] 含 NaN 时 w 仍可能正常 */
    if (!(u == u) || !(v == v) || !(w == w) || (float)fabs((double)w) < 1.0e-20f)
    {
        return LCV_ERR_SINGULAR;
    }
    *x_out = u / w;
    *y_out = v / w;
    return LCV_OK;
}

LCV_s32 LCV_TransformPoints(const LCV_Mat3 *H,
                            const LCV_Point2f *src,
                            LCV_Point2f *dst,
                            LCV_u16 count)
{
    LCV_u16 i;
    LCV_s32 ret;

    if (H == (const LCV_Mat3 *)0 || (src == (const LCV_Point2f *)0 && count > 0)
        || (dst == (LCV_Point2f *)0 && count > 0))
    {
        return LCV_ERR_ARG;
    }
    for (i = 0; i < count; i++)
    {
        LCV_Point2f p = src[i];
        ret = LCV_TransformPoint(H, p.x, p.y, &dst[i].x, &dst[i].y);
        if (ret != LCV_OK)
        {
            return ret;
        }
    }
    return LCV_OK;
}

/* ------------------------------------------------------------------ */
/* 相机几何 -> 俯视图（目标像素 -> 源像素的反向映射）                    */
/* ------------------------------------------------------------------ */

LCV_s32 lcv_birdseye_backward(const LCV_Camera *cam,
                              const LCV_GroundRoi *roi,
                              LCV_u16 out_w,
                              LCV_u16 out_h,
                              LCV_Mat3 *hb)
{
    float syaw, cyaw, spit, cpit, srol, crol;
    float x0x, x0y, x0z, y0x, y0y, y0z, zx, zy, zz;
    float xx, xy, xz, yx, yy, yz;
    float fx, fy, cx, cy, hgt;
    float m[9], p[9], g[9];
    float depth, dxw, dyw;
    LCV_Mat3 pm, gm, hbm;
    LCV_s32 ret;

    if (cam == (const LCV_Camera *)0 || roi == (const LCV_GroundRoi *)0 || hb == (LCV_Mat3 *)0)
    {
        return LCV_ERR_ARG;
    }
    if (out_w == 0 || out_h == 0 || out_w > LCV_MAX_IMAGE_DIM || out_h > LCV_MAX_IMAGE_DIM)
    {
        return LCV_ERR_ARG;
    }
    fx = cam->fx; fy = cam->fy; cx = cam->cx; cy = cam->cy;
    hgt = cam->height;
    if (!lcv_finite2(fx, fy) || !lcv_finite2(cx, cy) || !(hgt == hgt) || !(hgt > 0.0f))
    {
        return LCV_ERR_ARG;
    }
    if (!(fx > 0.0f) || !(fy > 0.0f))
    {
        return LCV_ERR_ARG;
    }
    if (!lcv_finite2(roi->x_min, roi->x_max) || !lcv_finite2(roi->y_min, roi->y_max))
    {
        return LCV_ERR_ARG;
    }
    if (!(roi->x_max > roi->x_min) || !(roi->y_max > roi->y_min))
    {
        return LCV_ERR_ARG;
    }
    if (!(cam->pitch == cam->pitch) || !(cam->yaw == cam->yaw) || !(cam->roll == cam->roll))
    {
        return LCV_ERR_ARG;
    }

    syaw = (float)sin((double)cam->yaw);
    cyaw = (float)cos((double)cam->yaw);
    spit = (float)sin((double)cam->pitch);
    cpit = (float)cos((double)cam->pitch);
    srol = (float)sin((double)cam->roll);
    crol = (float)cos((double)cam->roll);

    /* 俯仰 + 偏航后的相机基（世界：X右 Y前 Z上） */
    x0x = cyaw;        x0y = syaw;         x0z = 0.0f;
    zx  = -cpit * syaw; zy  = cpit * cyaw;  zz  = -spit;
    y0x = spit * syaw;  y0y = -spit * cyaw; y0z = -cpit;

    /* 绕光轴 roll（右手旋转 +Zc） */
    xx = crol * x0x + srol * y0x;
    xy = crol * x0y + srol * y0y;
    xz = crol * x0z + srol * y0z;
    yx = -srol * x0x + crol * y0x;
    yy = -srol * x0y + crol * y0y;
    yz = -srol * x0z + crol * y0z;

    /* 地面点 Pw=(X,Y,0)，相机相对坐标 P=(X,Y,-h)，
     * Pc = R * P，R 的行是相机三轴在世界中的方向。
     * 因此 Pc = M * [X,Y,1]^T，M 的列由 R 的列和 -h*第三列组成。 */
    m[0] = xx;  m[1] = xy;  m[2] = -hgt * xz;
    m[3] = yx;  m[4] = yy;  m[5] = -hgt * yz;
    m[6] = zx;  m[7] = zy;  m[8] = -hgt * zz;

    /* 深度检查：ROI 四个角都必须位于相机前方 */
    {
        float xs[2], ys[2];
        LCV_u8 ix, iy;
        xs[0] = roi->x_min; xs[1] = roi->x_max;
        ys[0] = roi->y_min; ys[1] = roi->y_max;
        for (iy = 0; iy < 2; iy++)
        {
            for (ix = 0; ix < 2; ix++)
            {
                depth = m[6] * xs[ix] + m[7] * ys[iy] + m[8];
                if (!(depth == depth) || !(depth > 0.0f))
                {
                    return LCV_ERR_GEOMETRY;
                }
            }
        }
    }

    /* P = K * M */
    p[0] = fx * m[0] + cx * m[6];
    p[1] = fx * m[1] + cx * m[7];
    p[2] = fx * m[2] + cx * m[8];
    p[3] = fy * m[3] + cy * m[6];
    p[4] = fy * m[4] + cy * m[7];
    p[5] = fy * m[5] + cy * m[8];
    p[6] = m[6];
    p[7] = m[7];
    p[8] = m[8];

    /* 目标像素 (u,v) -> 地面 (X,Y)：X = dxw*(u+0.5)+x_min,
     * Y = y_max - dyw*(v+0.5) */
    dxw = (roi->x_max - roi->x_min) / (float)out_w;
    dyw = (roi->y_max - roi->y_min) / (float)out_h;
    g[0] = dxw;  g[1] = 0.0f;  g[2] = roi->x_min + 0.5f * dxw;
    g[3] = 0.0f; g[4] = -dyw;  g[5] = roi->y_max - 0.5f * dyw;
    g[6] = 0.0f; g[7] = 0.0f;  g[8] = 1.0f;

    pm.m[0] = p[0]; pm.m[1] = p[1]; pm.m[2] = p[2];
    pm.m[3] = p[3]; pm.m[4] = p[4]; pm.m[5] = p[5];
    pm.m[6] = p[6]; pm.m[7] = p[7]; pm.m[8] = p[8];
    gm.m[0] = g[0]; gm.m[1] = g[1]; gm.m[2] = g[2];
    gm.m[3] = g[3]; gm.m[4] = g[4]; gm.m[5] = g[5];
    gm.m[6] = g[6]; gm.m[7] = g[7]; gm.m[8] = g[8];

    ret = lcv_mat3_mul(&pm, &gm, &hbm);
    if (ret != LCV_OK)
    {
        return ret;
    }
    {
        LCV_u8 k;
        for (k = 0; k < 9; k++)
        {
            if (!(hbm.m[k] == hbm.m[k]))
            {
                return LCV_ERR_GEOMETRY;
            }
        }
    }
    *hb = hbm;
    return LCV_OK;
}

LCV_s32 LCV_BirdseyeHomography(const LCV_Camera *cam,
                               const LCV_GroundRoi *roi,
                               LCV_u16 out_w,
                               LCV_u16 out_h,
                               LCV_Mat3 *H)
{
    LCV_Mat3 hb, hs;
    LCV_s32 ret;

    if (H == (LCV_Mat3 *)0)
    {
        return LCV_ERR_ARG;
    }
    ret = lcv_birdseye_backward(cam, roi, out_w, out_h, &hb);
    if (ret != LCV_OK)
    {
        return ret;
    }
    ret = LCV_InvertHomography(&hb, &hs);
    if (ret != LCV_OK)
    {
        return LCV_ERR_GEOMETRY;
    }
    ret = lcv_h_normalize(&hs);
    if (ret != LCV_OK)
    {
        return LCV_ERR_GEOMETRY;
    }
    *H = hs;
    return LCV_OK;
}
