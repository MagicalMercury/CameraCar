# LiteCV 1.0 — 单片机轻量几何视觉库（透视 / 仿射 / 相机俯视图）

面向 **Keil C251 + STC32G144K246** 的纯 C 几何视觉库：提供与 OpenCV 同语义的透视变换、
仿射变换、点变换与 warp，并额外提供“按相机高度/姿态直接生成地面俯视图（Bird's-Eye View）”的接口。

设计目标：任意高度的摄像头画面 → 俯视图；不依赖浮点逐像素运算、不使用 64 位整数、不申请堆内存、
不使用静态大缓冲区；像素缓冲全部由调用者提供。

---

## 1. 文件清单

| 文件 | 作用 |
|---|---|
| `litecv.h` | 公共头文件（所有类型、宏、函数声明与语义说明） |
| `litecv_internal.h` | 内部声明，仅两个 `.c` 使用 |
| `litecv_homography.c` | 单应矩阵/仿射矩阵/旋转矩阵、求逆、点变换、相机几何 → 俯视图矩阵 |
| `litecv_warp.c` | 定点 warp 引擎（最近邻/双线性/双三次，5 种边界模式，4 种像素格式） |
| `../../../host_test/`（与 `CameraCar` 同级，`D:\you\camcar\host_test`） | 主机端 OpenCV 逐像素对照测试（**不进 Keil 工程**） |
| `../../../host_test/run_host_test.sh` | 一键编译并运行主机测试 |

只在初始化阶段使用 `float`（`<math.h>` 的 `sin/cos/sqrt/fabs` 与矩阵求逆/归一化）。  
逐帧路径推荐用 `LCV_WarpPlan`（见第 6.1 节）：建计划时做完所有 float 运算，之后每次 `LCV_WarpPlanRun`
内部只有 32 位整数运算；实时循环里不再有求逆、不再有浮点、常见的俯视图/仿射场景还会走整行快速路径。

---

## 2. 接入 Keil（重要：先看许可说明）

1. 在 µVision 的 **User Sources** 组里添加 `Sources/LiteCV/litecv_homography.c` 和
   `Sources/LiteCV/litecv_warp.c`（当前仓库的 `CameraCar.uvproj` 已经添加好，新工程照此操作）。
2. **Options for Target → C251 → Include Paths** 添加 `.\Sources\LiteCV`（当前工程已添加；或写 `#include "../LiteCV/litecv.h"`）。
3. 在代码里 `#include "litecv.h"`。不需要额外 `.lib`，只需要标准 `<math.h>`。
4. 大缓冲请加 `xdata` 限定符放到 STC32G 的 128KB XRAM，例如：
   `static LCV_u8 xdata g_frame[160u * 120u];`  
   C251 单个 XDATA 段上限 64KB（`C172: segment too big`），大图请拆成多个数组/对象或分块处理。
5. 不要在成员/变量名里用 `data`、`code`、`near`、`far` 等 C251 存储区关键字（本库已避开）。

> **Keil 许可与构建实测（2026-12-25）**  
> 本机原先激活的是 `DK251 Developers Kit / Evaluation Version`：L251 只统计用户源码模块并限制 2048 字节，
> 原工程用户代码 978 字节（47%）所以能过，加入 LiteCV 后会报 `L250: CODE SIZE LIMIT EXCEEDED`。
> 激活正式许可后重测（`C:\msys64\tmp\lcvkeil\CameraCar` 临时副本：加入两个 `.c`、Include Path 加
> `.\Sources\LiteCV`、测试 main 调用全部 API/格式/插值/边界分支）：
> **`UV4.exe -r ...` 构建 0 Error(s), 0 Warning(s)，生成 HEX**，Map 中不再有 RESTRICTED 提示。
> `Program Size: data=8.6 edata+hdata=2816 xdata=44256 const=333 code=22328`
> （其中 LiteCV 自身 13,244 字节；xdata 为测试用 120×90 RGB888 源帧 + 72×54 输出帧）。
> 真实工程现在已经接入：`CameraCar.uvproj` 的 User Sources 已添加两个 `.c`、C251 Include Path 已添加
> `.\Sources\LiteCV`；`Sources/main.c` 增加了 `App_BirdseyeInit()` / `App_BirdseyeFrame()` 示例
> （160×120 灰度帧 → 96×64 俯视图，启动时对空帧冒烟一次；摄像头驱动填好 `g_cam_frame` 后按帧调用）。
> 真实工程 UV4 构建实测：**0 Error(s), 0 Warning(s)**，生成 HEX；
> `Program Size: data=8.6 edata+hdata=2730 xdata=25536 const=312 code=21928`（xdata 为 160×120 灰度帧 + 96×64 输出）。
>
> **优化后复测（2026-12-27，Keil C251 V5.60 Eval 版）**  
> 全量重建（`UV4.exe -r CameraCar.uvproj -j0`）：全部 12 个 `.c` 编译通过，**0 Error(s), 0 Warning(s)**；
> 链接阶段仅剩 Eval 版固有的 `L250: CODE SIZE LIMIT ... USED: 6024H BYTE (1201%)`
> （限制 `0800H`=2048 字节，与源码无关，需正式许可才能生成 HEX）。
> `Program Size: data=8.6 edata+hdata=3812 xdata=25536 const=312 code=31790`  
> 相同环境下的基线（未优化）为 `edata+hdata=2730 xdata=25536 const=312 code=21937`（USED `39A7H`，720%）。
> LiteCV 本体代码：13,244B → **23,062B**（`litecv_warp.c` 6,813→16,455B，`litecv_homography.c` 6,431→6,607B）。
> 增量主要来自整行特化函数：选择函数用函数指针表引用全部「插值×格式」变体，`REMOVEUNUSED` 不会裁掉它们；
> 对 144KB Flash 的 STC32G144K246 约占 16%（若只保留 GRAY8 线性俯视图，按未裁函数大小估算可省约 7KB）。
>
> **编译前置说明**：本仓库缺少厂商头文件 `stc32g144k246.h`、`ai_usb.h`（原样克隆会报 `C318`/大量未定义寄存器），
> 上述实测是在临时副本中补入同型号头文件后得到的；本次改动未修改这两个头文件，也未把它们加入仓库。

---

## 3. 快速上手：相机几何 → 俯视图

```c
#include "litecv.h"

/* 像素缓冲由摄像头驱动/调用者提供；大数组放 XDATA */
static LCV_u8 xdata g_frame[160u * 120u];   /* 摄像头灰度帧 */
static LCV_u8 xdata g_bev[96u * 64u];      /* 俯视图输出   */

void LiteCV_Demo(void)
{
    LCV_Camera cam;
    LCV_GroundRoi roi;
    LCV_Image src, dst;
    LCV_s32 ret;

    /* 内参：fx/fy 单位=像素（= 焦距mm / 像元尺寸mm），cx/cy 为主点 */
    cam.fx = 120.0f; cam.fy = 120.0f;
    cam.cx = 79.5f;  cam.cy = 59.5f;
    cam.height = 300.0f;                 /* 相机离地 300（与 ROI 同单位，例如毫米） */
    cam.pitch = LCV_DEG2RAD(20.0f);     /* 光轴向下 20°；π/2 = 垂直向下 */
    cam.roll = 0.0f;
    cam.yaw = 0.0f;

    /* 俯视图覆盖的地面矩形：横向 ±250，前向 300..1100
     * （y_min 太小时最近的地面会落到相机图像下边界之外，俯视图底部会出现整片填充值；
     *   160x120、fx=fy=120、h=300、pitch=20° 时 y_min 至少约 286 才能四角都在画面内） */
    roi.x_min = -250.0f; roi.x_max = 250.0f;
    roi.y_min = 300.0f;  roi.y_max = 1100.0f;

    src.pixels = g_frame; src.width = 160; src.height = 120; src.stride = 0; src.format = LCV_FMT_GRAY8;
    dst.pixels = g_bev;   dst.width = 96;  dst.height = 64;  dst.stride = 0; dst.format = LCV_FMT_GRAY8;

    /* 一步到位：内部直接求“目标像素 -> 源像素”，不需要用户求逆 */
    ret = LCV_WarpBirdseye(&src, &dst, &cam, &roi,
                           LCV_INTER_LINEAR, LCV_BORDER_CONSTANT, 0);
    /* ret == LCV_ERR_GEOMETRY 表示 ROI 有角落落在相机后方/地平线上 */
}
```

**“任意高度”**：修改 `cam.height` 后再次调用即可（矩阵按当前高度重新计算）。
相机参数固定的实时循环里，**不要每帧调用上面的接口**（每次都会重新算 sin/cos、求逆和定点化），
应在初始化时建一次 `LCV_WarpPlan`，每帧只调用 `LCV_WarpPlanRun`：

```c
static LCV_WarpPlan g_plan;              /* 建好只读；可放 edata/全局 */

void App_Init(void)
{
    LCV_s32 ret = LCV_WarpPlanInitBirdseye(&g_plan, 160, 120, 96, 64,
                                           &cam, &roi, LCV_FMT_GRAY8,
                                           LCV_INTER_LINEAR, LCV_BORDER_CONSTANT, 0);
    if (ret != LCV_OK || g_plan.roi_corners_in != 4u)
    {
        /* 参数/几何非法，或 ROI 有角落超出相机画面（roi_corners_in 0..4） */
    }
}

void App_OnNewFrame(const LCV_Image *src, LCV_Image *dst)   /* 每帧 */
{
    LCV_s32 ret = LCV_WarpPlanRun(src, dst, &g_plan);       /* 内部纯整数，无 float */
    if (ret != LCV_OK) { /* 图像尺寸/格式与计划不一致等 */ }
}
```

四点标定（已有 `H`）的场景同理：`LCV_WarpPlanInit(&plan, src_w, src_h, dst_w, dst_h, &H, flags, ...)`
建计划后每帧 `LCV_WarpPlanRun`；`LCV_WarpPerspective` / `LCV_WarpBirdseye` 现在就是
“Init + Run” 的薄封装，结果与计划接口逐位一致。

### 输出图像与 ROI 的对应关系

- 俯视图的**最上面一行是远处**（`y_max`），**最下面一行是近处**（`y_min`）；`x_min` 在左、`x_max` 在右。
- 目标像素 `(u,v)` 的像素中心对应：
  - `X = x_min + (u + 0.5) * (x_max - x_min) / out_w`
  - `Y = y_max - (v + 0.5) * (y_max - y_min) / out_h`
- 想让俯视图的横纵比例与真实地面一致，请让 `out_w / out_h` 约等于 `(x_max-x_min) / (y_max-y_min)`。

---

## 4. 四点标定（不知道内参/安装角时，最接近 OpenCV 的用法）

选地面上一个矩形的四个角在相机画面里的位置，指定它们在俯视图里的目标位置，
求 `H (源 -> 目标)` 后直接 `LCV_WarpPerspective`：

```c
LCV_Point2f src_pts[4] = { {20,100}, {140,100}, {150,30}, {10,30} }; /* 画面里的地面四角 */
LCV_Point2f dst_pts[4] = { {0,63},   {95,63},   {95,0},   {0,0}   }; /* 近左、近右、远右、远左 */
LCV_Mat3 H;

LCV_GetPerspectiveTransform(src_pts, dst_pts, &H);
LCV_WarpPerspective(&src, &dst, &H, LCV_INTER_LINEAR, LCV_BORDER_CONSTANT, 0, LCV_WARP_DEFAULT);
```

- 点序任意，只要 `src[i]` 与 `dst[i]` 对应；四点中任意三点不能共线（近共线会损失精度，返回 `LCV_ERR_SINGULAR` 或精度下降）。
- 目标点坐标决定俯视图的比例尺：要米制俯视图，让目标点间距与地面实际距离成比例。
- 只改相机**高度**时，几何模型接口会自动反映透视变化；四点标定得到的 `H` 只对那个高度/姿态成立，需要重新标定或改用相机模型接口。
- 实时循环里请建一次计划：`LCV_WarpPlanInit(&plan, src_w, src_h, dst_w, dst_h, &H, LCV_WARP_DEFAULT, format, interpolation, border_mode, border_value)`，每帧只调 `LCV_WarpPlanRun`。

---

## 5. 相机几何约定与推导

### 坐标

- 世界坐标：`X` 向右、`Y` 向前（车头方向）、`Z` 向上；地面为 `Z = 0`；相机光心位于 `(0, 0, height)`。
- 相机坐标（与 OpenCV 的 K 矩阵一致）：`x` 向右、`y` 向下（图像方向）、`z` 沿光轴向前。
  `u = fx*Xc/Zc + cx`，`v = fy*Yc/Zc + cy`；像素中心为整数坐标，左上角为 `(0,0)`。

### 姿态角（弧度）

| 参数 | 定义 | 正值方向 |
|---|---|---|
| `pitch` | 光轴俯仰 | 向下（0=水平前看，π/2=垂直向下） |
| `yaw` | 绕世界竖直轴（+Z） | 相机向左转 |
| `roll` | 绕相机光轴（+Zc） | 右手旋转（相机 x 轴转向 y 轴/图像向下方向） |

对应的旋转矩阵（相机三轴在世界坐标中的行向量，`R_cw`）：

```
R0 = [1  0  0; 0  0 -1; 0  1  0]
R  = Rz(-roll) * Rx(pitch) * R0 * Rz(-yaw)
```

### 矩阵

地面点 `(X,Y)` 相对相机为 `(X, Y, -height)`，相机坐标为 `Pc = M * [X,Y,1]^T`，
其中 `M = [R 的第0列, R 的第1列, -height * R 的第2列]`；投影矩阵 `P = K * M`。
目标像素到地面的仿射：`X = x_min + (u+0.5)*dx`，`Y = y_max - (v+0.5)*dy`（`dx=(x_max-x_min)/out_w`，`dy=(y_max-y_min)/out_h`）。
于是“**目标像素 -> 源像素**”的反向映射为 `Hback = P * G`，`G` 是上面的像素 -> 地面仿射。
`LCV_BirdseyeHomography` 返回它的逆（`源 -> 目标`，`H[8]=1`），与 OpenCV 约定一致。

验证：主机测试用 OpenCV 独立构造同一旋转矩阵 + 射线投射渲染相机画面，再用本库还原俯视图，
在 h=150/300/400/800（含 roll/yaw 与 pitch=90° 顶视）下，有效像素平均灰度误差 0.15~0.57 级（最大 6 级，出现在 h=800 的远处）。

> 广角镜头有畸变时，纯单应模型不是严格的“完美俯视图”：可先用 4 点标定覆盖实际工作区域（近 ROI 内近似最好），
> 或先做镜头去畸变再送入本库。本库不包含镜头畸变模型。

### 内参怎么来

- `fx`、`fy`：`焦距(mm) / 像元尺寸(mm)`（例如 2.8mm 镜头、3.75µm 像元 → 约 747 像素）。
- `cx`、`cy`：主点，一般取 `(width-1)/2`、`(height-1)/2`（镜头装配有偏差时需标定）。
- `height` 与 `LCV_GroundRoi` 必须使用同一长度单位。

---

## 6. API 与 OpenCV 对照

| OpenCV | LiteCV | 说明 |
|---|---|---|
| `cv::getPerspectiveTransform` | `LCV_GetPerspectiveTransform` | 4 对点求 `H`（源→目标），内部 Hartley 归一化 + 部分主元消元，返回 `H[8]=1` |
| `cv::getAffineTransform` | `LCV_GetAffineTransform` | 3 对点求仿射（3x3，最后一行 0,0,1） |
| `cv::getRotationMatrix2D` | `LCV_GetRotationMatrix2D` | angle 正值为逆时针（图像坐标 y 向下） |
| `cv::invert`（3x3） | `LCV_InvertHomography` | 部分主元 Gauss-Jordan，奇异返回 `LCV_ERR_SINGULAR` |
| `cv::perspectiveTransform` | `LCV_TransformPoint` / `LCV_TransformPoints` | 齐次除法，`w≈0` 返回奇异 |
| `cv::warpPerspective` | `LCV_WarpPerspective` | 见下方参数；= PlanInit + PlanRun 的便捷封装 |
| `cv::warpAffine` | `LCV_WarpAffine` | 复用透视引擎 |
| — | `LCV_WarpPlanInit` / `LCV_WarpPlanInitBirdseye` | 预计算计划：`H` 求逆、归一化、定点化、快速路径准备一次完成 |
| — | `LCV_WarpPlanRun` | 按计划执行一帧 warp（纯整数，无 float；见 6.1 节） |
| — | `LCV_BirdseyeHomography` / `LCV_WarpBirdseye` | 相机高度/姿态 → 俯视图 |

### warp 参数

```c
LCV_s32 LCV_WarpPerspective(const LCV_Image *src, LCV_Image *dst, const LCV_Mat3 *M,
                            LCV_u8 interpolation, LCV_u8 border_mode,
                            LCV_u32 border_value, LCV_u32 flags);
```

- `interpolation`：`LCV_INTER_NEAREST` / `LCV_INTER_LINEAR` / `LCV_INTER_CUBIC`
- `border_mode`：`LCV_BORDER_CONSTANT` / `REPLICATE` / `REFLECT101` / `WRAP` / `REFLECT`
  （不支持 OpenCV 的 `BORDER_TRANSPARENT`：本库始终写满目标图）
- `flags`：`LCV_WARP_DEFAULT` 时 `M` 把**源像素**映射到**目标像素**（OpenCV 约定）；
  含 `LCV_WARP_INVERSE_MAP` 时 `M` 直接是**目标像素 -> 源像素**（等价 OpenCV `WARP_INVERSE_MAP`）。
- `border_value`：GRAY8 取低 8 位；RGB565 取低 16 位数值（`RRRRRGGGGGGBBBBB`，字节序由 format 决定）；
  RGB888 取低 24 位 `0xRRGGBB`。
- `dst->width/height` 决定输出尺寸；`dst->format` 必须与 `src->format` 相同；`stride=0` 表示自动；
  源/目标缓冲不能重叠；目标图所有像素都会被写入。
- `M` 默认（非 INVERSE_MAP）每次调用会做一次 float 求逆；固定相机/固定参数的实时循环请改用
  `LCV_WarpPlan`（6.1 节），把求逆、归一化与定点化移出逐帧路径。

### 6.1 预计算计划 `LCV_WarpPlan`（实时路径推荐）

`LCV_WarpPlan` 保存一次 warp 全部“与帧无关”的信息：`H(目标->源)` 求逆/归一化后的 Q16 系数、
目标尺寸、格式、插值/边界方式，以及整行快速路径的预计算量。

```c
typedef struct {
    LCV_s32 a, b, c;        /* x 分子：a*s + b*t + c，Q16，单位=源像素 */
    LCV_s32 d, e, f;        /* y 分子：d*s + e*t + f，Q16，单位=源像素 */
    LCV_s32 g, h, i;        /* 分母：g*s + h*t + i，Q16（>= 65536）   */
    LCV_u16 src_w, src_h, dst_w, dst_h;
    LCV_u32 border_value;   /* 常量边界值（已按 format 截断） */
    LCV_u8  format, interpolation, border_mode;
    LCV_u8  roi_corners_in; /* Birdseye：ROI 落回源图内的角点个数 0..4；矩阵计划为 0xFF */
    LCV_u8  reserved[4];
} LCV_WarpPlan;

LCV_s32 LCV_WarpPlanInit(LCV_WarpPlan *plan,
                         LCV_u16 src_w, LCV_u16 src_h, LCV_u16 dst_w, LCV_u16 dst_h,
                         const LCV_Mat3 *M, LCV_u32 flags,
                         LCV_u8 format, LCV_u8 interpolation,
                         LCV_u8 border_mode, LCV_u32 border_value);

LCV_s32 LCV_WarpPlanInitBirdseye(LCV_WarpPlan *plan,
                                 LCV_u16 src_w, LCV_u16 src_h, LCV_u16 dst_w, LCV_u16 dst_h,
                                 const LCV_Camera *cam, const LCV_GroundRoi *roi,
                                 LCV_u8 format, LCV_u8 interpolation,
                                 LCV_u8 border_mode, LCV_u32 border_value);

LCV_s32 LCV_WarpPlanRun(const LCV_Image *src, LCV_Image *dst, const LCV_WarpPlan *plan);
```

- **建计划（允许 float）**：求逆（`flags` 不含 `LCV_WARP_INVERSE_MAP` 时）、相机几何、分母四角取正归一化、
  Q16 定点化、快速路径选择都在这一步完成；`LCV_WarpPlanInitBirdseye` 还会统计 `roi_corners_in`。
- **每帧 `LCV_WarpPlanRun`**：不做求逆、不调用任何浮点函数，只做整数斜坡与采样/写像素；
  内部仍会校验 `src/dst` 的宽高是否等于计划里的 `src_w/h`、`dst_w/h`（不一致返回 `LCV_ERR_ARG`，
  格式不一致返回 `LCV_ERR_FORMAT`），并检查 stride 与缓冲重叠；`stride` 可以在 `Image` 里逐帧给。
- **`roi_corners_in`（仅 Birdseye 计划）**：把目标俯视图的四个角 `(0,0)`、`(dst_w-1,0)`、`(0,dst_h-1)`、
  `(dst_w-1,dst_h-1)` 用 `Hback` 映射回源图，统计落在画幅 `[-0.5, w-0.5]×[-0.5, h-0.5]` 内的个数。
  `==4` 表示整个 ROI 都在相机视野内；`<4` 表示有角点超出画面，超出部分会被填成 `border` 常数（无效数据）。
  该字段只是**提示**，不改变函数返回码（返回码仍只反映几何/参数是否非法）；调用方可用它做参数自检，
  例如把非 4 视为配置错误。注意只检查了四个角：ROI 四条边在一般透视下是直线段，四角在内则整条边在内。
- **计划与参数绑定**：`src/dst` 尺寸、格式、相机参数、ROI 变了必须重建计划；建好后只读，
  可多个输出缓冲复用同一计划，也可放在全局/`edata`。
- **快速整行路径**：当 `border_mode == LCV_BORDER_CONSTANT` 且 `g == 0 && d == 0`（分母与 x 无关、
  y 分子与 x 无关，例如 `roll = yaw = 0` 的俯视图）时，按「插值×像素格式」调用特化整行函数：
  `y` 的行指针与纵向权重每行只算一次，`x` 斜坡内联，避开逐像素函数调用与边界分支；
  典型 GRAY8 双线性俯视图由“每像素三层函数调用（`lcv_sample_any`→`lcv_sample_linear`→`lcv_fetch_const`）
  + 逐点边界判断”变为“1 次 Q16 乘法 + 4 读 1 写 + 斜坡，全部内联”。
  该路径与原通用路径**逐位一致**（见第 8 节对照测试）；不满足条件（旋转/一般透视/非 CONSTANT 边界/
  RGB 下的双三次）自动回退通用路径，结果与旧实现完全相同。

### 像素格式

| format | 每像素 | 布局 |
|---|---|---|
| `LCV_FMT_GRAY8` | 1 字节 | Y |
| `LCV_FMT_RGB565_BE` | 2 字节 | 高字节在前（OV7670/OV2640 FIFO 常见顺序） |
| `LCV_FMT_RGB565_LE` | 2 字节 | 低字节在前 |
| `LCV_FMT_RGB888` | 3 字节 | R, G, B |

### 插值/边界语义（与 OpenCV 5.1 实测对齐）

- **最近邻**：取整方式为“四舍六入五成双”（0.5 取偶），与 OpenCV `cvRound` 一致；
  源坐标差 0.001 像素就可能落在边界两侧选到不同源像素——这是最近邻的固有性质。
- **双线性**：Q10 亚像素权重；越界采样点按 border 规则取值后**参与加权**（`BORDER_CONSTANT` 时用 `border_value` 补点，与 OpenCV 实测一致）。
- **双三次**：a = -0.75，32 级亚像素 Q8 权重表，4x4 tap；越界 tap 按 border 规则处理。
- 边界索引：`REPLICATE` 夹取；`REFLECT101` 周期 `2(n-1)`（不含边缘）；`REFLECT` 周期 `2n`（含边缘）；`WRAP` 取模。
- 固定点 warp 与 OpenCV 8U warp（内部亚像素量化到 1/32 像素）并非逐位相同：
  双线性/最近邻差异只出现在边界像素（≤2 灰度级），双三次在平滑图上一致、在边界/1/32 量化格上有稀疏偏差。
  本库的亚像素是 Q16（双线性权重 Q10、双三次权重 Q8），实际精度不低于 OpenCV 8U 的 1/32 像素量化。

---

## 7. 资源与性能

- **逐像素**：无浮点、无 64 位整数、无堆分配、无静态缓冲；`LCV_WarpPlanRun` 内不调用任何 `<math.h>` 函数。
- **算法**：把 `H` 按归一化目标坐标 `s=u/W, t=v/H` 重排，并把分母在四角取正后归一化到最小值 ≥ 1/0.95 = 1.0526
  （Q16 下分母 ≥ 69000，16 位倒数字长不溢出）。这些（以及求逆）都在 `LCV_WarpPlanInit*` 里完成一次，每帧：
  - 分子/分母对 `u` 是线性函数，用“商 + 余数累加”斜坡推进（不随宽度累积误差）；
  - 每行先按 `t=v/H` 算 `nx/ny/den`（1 次 32 位除法 + 3 次 Q16 乘法，整帧仅 `dst_h` 次）；
  - **分母与 `u` 无关时（如相机 roll=yaw=0 的俯视图）整行只求一次倒数** `inv = round(2^32/den)`；
  - **y 分子也与 `u` 无关时（典型俯视图/仿射缩放）走整行快速路径**：每像素 1 次 Q16 乘法取源 x、
    4 次读 + 1 次写、整数像素斜坡，无逐像素函数调用、无逐点边界分支（边界用无符号一次比较，
    越界像素直接取常量 `border_value`）；行越出源图时立即回退通用路径；
  - 其余情形（分母逐像素变化，仍每像素一次 32 位除法；非 CONSTANT 边界；RGB 双三次）走通用路径，
    语句与原实现一致，结果逐位相同。
- **RAM**：库本身没有静态大数组；Keil Map 实测（`REMOVEUNUSED, NOOVERLAY`）库函数局部变量/栈帧占
  **3,812B EDATA+HDATA**（基线 2,730B；增量来自整行函数寄存器溢出槽与新增局部量，`LCV_GetPerspectiveTransform`
  的 8x8 增广矩阵 612B 仍是最大单块）；`LCV_WarpPlan` 本体 52B，`LCV_WarpPerspective` 在线栈上各建一个。
  像素缓冲完全由调用者提供。
- **Flash 代码**（C251 V5.60 实测）：新版 `litecv_homography.c` 6,607B + `litecv_warp.c` 16,455B = **23,062B**
  （基线 6,431 + 6,813 = 13,244B）。因为 `lcv_select_row_proc` 用函数指针表引用全部「插值×格式」变体，
  **`REMOVEUNUSED` 不会裁掉未用到的特化**（整行函数合计约 9.8KB）。若 Flash 紧张，可删减
  `lcv_select_row_proc` 中不需要的分支及对应 `LCV_DEF_ROW_*` 实例化（只留 GRAY8 双线性约省 7KB）；
  本次保留全功能，对 144KB Flash 的 STC32G144K246 约占 16%。
- **精度注意**：C251 默认 `double` 等于 32 位 `float`；四点近共线/近退化的标定会因条件数大而放大误差
  （实测良态四点映射误差约 6e-5 像素；极端随机四点最大约 0.04 像素）。请选择分散良好的标定点。
- **未在实板上测帧率**：主机对照不等价于 C251 时序。旧实现每帧的重开销（求逆 + 归一化 + 浮点）已移出，
  但收益幅度建议用 Keil 软仿真/翻转 IO 在目标板上实测确认。

---

## 8. 主机端测试（OpenCV 5.1 逐像素对照）

```bash
cd D:/you/camcar/host_test      # 与 CameraCar 同级，不在 Keil 工程内
./run_host_test.sh
```

依赖：MSYS2 UCRT64 的 `gcc/g++` 与 OpenCV 5.1（`/c/msys64/ucrt64/include/opencv5`、`-lopencv_geometry`）。
OpenCV 4 需把 `OPENCV_INC` 设为 `include/opencv4`，脚本会自动检测是否链接 `opencv_geometry`。
测试内容：

1. `GetPerspectiveTransform` / `InvertHomography` / `TransformPoint` 与 OpenCV 对照（200 组良态 + 100 组任意随机点）；
2. `GetAffineTransform` / `GetRotationMatrix2D` 与 OpenCV 对照；
3. `WarpPerspective` / `WarpAffine`：GRAY8 / RGB888 / RGB565，3 种插值 × 5 种边界 × 普通/INVERSE_MAP，
   13 个变换矩阵（透视 + 旋转缩放 + 微透视），与 OpenCV 逐像素对照；
4. 相机几何：`BirdseyeHomography` 的映射与 OpenCV 投影矩阵推导对照；
   `WarpBirdseye` 对“射线投射渲染的相机画面”的端到端还原（多高度/姿态，含顶视 90°）；
5. 接口健壮性（空指针、格式不匹配、stride 过小、奇异矩阵、非法 ROI 等）。

最近一次结果：**2323 checks, 0 failures**。关键数字：

| 项目 | 结果 |
|---|---|
| 良态四点单应角点误差 / 点映射差 / 求逆差 | 0.00006 / 0.00006 / 0.00005 像素 |
| 仿射映射差 / 旋转矩阵差 | 0.00345 像素 / 0.00026 像素 |
| 双线性（灰/888）vs OpenCV | 最大 2 / 1 灰度级，超过 2 级的像素 0 |
| RGB565 双线性 vs OpenCV（按 565 通道） | 最大 1 级，超过 2 级的像素 0 |
| 最近邻 vs OpenCV | 仅 0.1~0.2% 的边界像素因 0.001 像素级坐标差选到相邻源像素（固有性质） |
| 俯视图几何（多高度/姿态） | 映射回环误差 0.0001 像素 |
| 俯视图端到端（平滑地面纹理，有效像素） | 平均误差 0.15~0.57 灰度级，最大 6 级 |
| `WarpPerspective(H)` 与 `WarpBirdseye` 一致性 | 最大 1 级 |

> 双三次用平滑源图对照；随机噪声图上 OpenCV 8U warp 的 1/32 像素量化差会被高频纹理放大，
> 不适合作为 cubic 的判据（详见测试源码注释）。

### 8.1 新旧实现逐位对照（2026-12-27，无 OpenCV 依赖）

用 MinGW gcc 8.1 把同一份对照程序分别与「优化前源码」「优化后源码」「优化后源码 + `-DTEST_PLAN`（走计划接口）」
链接成三个主机程序，stdout 全部为二进制（返回码 i32 + 目标缓冲全部字节 + 矩阵/点变换 float 位模式），
三份输出各 **1,718,072 字节，`cmp` 两两完全相同**（旧==新，旧==计划接口）：

- 4 种像素格式 × 3 种插值 × 5 种边界 × 2 种 flags（默认/INVERSE_MAP）× 6 个矩阵（仿射缩放、旋转、
  含透视项 `g,h=4e-4/2e-4` 与 `-8e-4/6e-4`、恒等），40×30 → 32×24；
- 11 组尺寸（含 1×1、1×5、5×1、2×2、3×3、4×4、2×9→7×2、9×2→2×7、64×48→96×64）× 4 格式 × 3 插值 × 边界；
- 11 组俯视图（含 roll/yaw 非零、顶视 90°、4 种格式、3 种插值、常边界与非 CONSTANT 边界）；
- 12 组非零 stride（源 80 / 目标 50）对照；
- 全部错误路径返回码：空指针、非法 flags/插值/边界、奇异矩阵、格式不匹配/未知、尺寸 0、stride 过小、
  源目标重叠、空像素、`w≈0`、共线退化、ROI 跨地平线/非法/height=0。

说明：本仓库原 `host_test`（OpenCV 逐像素对照）需要在作者本机 `D:/you/camcar/host_test` 运行，
本次环境没有该目录与 OpenCV 5.1，**未重跑**；上面的逐位对照已证明新实现对旧实现的输出（含全部快速路径）
逐字节不变。新增的输入校验（NaN/Inf、scale=0 等）只改变非法输入的返回码，不改变任何合法输入的结果。

---

## 9. 已知限制 / 错误码

| 错误码 | 含义 |
|---|---|
| `LCV_OK` | 成功 |
| `LCV_ERR_ARG` | 空指针、尺寸/参数非法、src/dst 重叠 |
| `LCV_ERR_SINGULAR` | 矩阵奇异/退化、w≈0 |
| `LCV_ERR_GEOMETRY` | ROI 跨过地平线/相机后方；warp 的分母在目标画幅内变号 |
| `LCV_ERR_FORMAT` | 未知格式或 src/dst 格式不一致 |
| `LCV_ERR_RANGE` | 定点系数/坐标超出 Q16 表示范围（极端 ROI 或超大图） |

- 不包含镜头畸变、颜色空间转换、图像编解码；
- 不支持 `BORDER_TRANSPARENT`，不支持 `INTER_AREA`（透视 warp 本身也不用它）；
- 源/目标图宽高上限 `LCV_MAX_IMAGE_DIM = 32767`（Q16 坐标表示能力），实际受 RAM 限制；
- warp 要求分母在目标画幅内不变号（不能跨奇异线）；俯视图接口会先检查 ROI 深度并返回 `LCV_ERR_GEOMETRY`；
- 不做多通道（>4）与像素类型转换；`LCV_WarpAffine` 的 `M` 请使用 3x3（最后一行 0,0,1）；
- `LCV_BirdseyeHomography` 只建模针孔相机与平面地面；不修正镜头畸变。

---

## 10. 在真实工程里最小的使用顺序

```c
/* 初始化（只做一次）：建俯视图计划，同时检查 ROI 是否全在视野内 */
LCV_Camera cam = { ... };
LCV_GroundRoi roi = { ... };
LCV_Image src = { ... }, dst = { ... };
static LCV_WarpPlan plan;
LCV_s32 err = LCV_WarpPlanInitBirdseye(&plan, src.width, src.height, dst.width, dst.height,
                                       &cam, &roi, src.format, LCV_INTER_LINEAR,
                                       LCV_BORDER_CONSTANT, 0);
if (err != LCV_OK || plan.roi_corners_in != 4u) { /* 调 ROI/内参，或检查几何 */ }

/* 每帧：src.pixels 换成最新一帧，其它字段不变；Run 内部纯整数 */
err = LCV_WarpPlanRun(&src, &dst, &plan);
```

如果以后高度会变：把 `cam.height` 改掉后重新调用 `LCV_WarpPlanInitBirdseye` 重建计划即可；
几何计算只做少量 float 运算与 3 组 sin/cos，只在建计划时发生，不在逐帧路径上。

---

## 11. 更新记录

**2026-12-27（性能优化 + 健壮性）**

- 新增 `LCV_WarpPlan` / `LCV_WarpPlanInit` / `LCV_WarpPlanInitBirdseye` / `LCV_WarpPlanRun`：
  把 `H` 求逆、浮点归一化、定点化全部移到初始化；每帧 `Run` 无浮点、无求逆，并校验图像尺寸/格式/stride/重叠。
- 新增整行快速路径（`border=CONSTANT` 且 `g==0 && d==0`）：按「插值×像素格式」特化，结果与原通用路径逐位一致；
  其他情形自动回退通用路径。`LCV_WarpPerspective` / `LCV_WarpBirdseye` 改为 Init+Run 封装，输出逐位不变。
- `LCV_WarpPlanInitBirdseye` 增加 `plan->roi_corners_in`：四个 ROI 角点映射回源图后仍在画幅内的个数（0..4）。
  实测本工程参数（160×120、fx=fy=120、h=300、pitch=20°、ROI x±250、y 300..1100）：
  `roi_corners_in=4`，96×64 俯视图无边界填充；旧参数 `y_min=120` 时为 2，1,056/6,144（17.2%）个输出像素为填充值。
- 安全性：`LCV_GetAffineTransform` / `LCV_GetRotationMatrix2D` / `LCV_TransformPoint` 拒绝 NaN/Inf 输入；
  旋转矩阵 `scale==0` 返回 `LCV_ERR_SINGULAR`；`LCV_TransformPoint` 同时检查 u/v 是否 NAN。
- `Sources/main.c`：改用计划接口；ROI `y_min` 120→300 并在初始化检查 `roi_corners_in==4`；
  `App_BirdseyeFrame` 返回 `LCV_s32` 不再吞返回码；`delay_us(0)`/`delay_ms(0)` 直接返回（原来 do-while 会回绕成 65536 次）；
  补充帧同步（双缓冲 + `volatile` 就绪标志）的接入注释。
- 主机端逐位对照见 8.1 节；Keil C251 编译 0 Error / 0 Warning（Eval 版链接仍受 2048B 许可限制，见第 2 节）。
