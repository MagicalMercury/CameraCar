#ifndef LITECV_INTERNAL_H
#define LITECV_INTERNAL_H

/* LiteCV 内部接口：仅供 litecv_homography.c / litecv_warp.c 使用 */

#include "litecv.h"

/* 每个像素占用的字节数；未知格式返回 0 */
LCV_u8 lcv_pixel_bytes(LCV_u8 format);

/* out = a * b（3x3，行主序） */
LCV_s32 lcv_mat3_mul(const LCV_Mat3 *a, const LCV_Mat3 *b, LCV_Mat3 *out);

/* 求“目标像素 -> 源像素”的映射（俯视图反向映射），内部不做归一化 */
LCV_s32 lcv_birdseye_backward(const LCV_Camera *cam,
                              const LCV_GroundRoi *roi,
                              LCV_u16 out_w,
                              LCV_u16 out_h,
                              LCV_Mat3 *h_dst2src);

/* warp 核心：Hback 直接把目标像素映射到源像素 */
LCV_s32 lcv_warp_backward(const LCV_Image *src,
                          LCV_Image *dst,
                          const LCV_Mat3 *h_dst2src,
                          LCV_u8 interpolation,
                          LCV_u8 border_mode,
                          LCV_u32 border_value);

#endif /* LITECV_INTERNAL_H */
