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

只在初始化阶段使用 `float`（`<math.h>` 的 `sin/cos/sqrt/fabs`），逐像素循环全部为 32 位整数运算。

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

    /* 俯视图覆盖的地面矩形：横向 ±250，前向 120..1100 */
    roi.x_min = -250.0f; roi.x_max = 250.0f;
    roi.y_min = 120.0f;  roi.y_max = 1100.0f;

    src.pixels = g_frame; src.width = 160; src.height = 120; src.stride = 0; src.format = LCV_FMT_GRAY8;
    dst.pixels = g_bev;   dst.width = 96;  dst.height = 64;  dst.stride = 0; dst.format = LCV_FMT_GRAY8;

    /* 一步到位：内部直接求“目标像素 -> 源像素”，不需要用户求逆 */
    ret = LCV_WarpBirdseye(&src, &dst, &cam, &roi,
                           LCV_INTER_LINEAR, LCV_BORDER_CONSTANT, 0);
    /* ret == LCV_ERR_GEOMETRY 表示 ROI 有角落落在相机后方/地平线上 */
}
```

**“任意高度”**：修改 `cam.height` 后再次调用即可（矩阵按当前高度重新计算）。
相机参数固定的实时循环里，建议初始化时算一次矩阵、每帧只做 warp：

```c
LCV_Mat3 H;  /* 源相机像素 -> 俯视图像素 */
LCV_BirdseyeHomography(&cam, &roi, dst.width, dst.height, &H);
/* 每帧： */
LCV_WarpPerspective(&src, &dst, &H, LCV_INTER_LINEAR, LCV_BORDER_CONSTANT, 0, LCV_WARP_DEFAULT);
```

`LCV_WarpBirdseye` 每次都重新计算几何（含 3 组 sin/cos），实时循环里优先用上面的预计算 H。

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
| `cv::warpPerspective` | `LCV_WarpPerspective` | 见下方参数 |
| `cv::warpAffine` | `LCV_WarpAffine` | 复用透视引擎 |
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
- `M` 默认（非 INVERSE_MAP）每次调用会做一次 float 求逆；固定相机请预计算 `H`。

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

- **逐像素**：无浮点、无 64 位整数、无堆分配、无静态缓冲。
- **算法**：把 `H` 按归一化目标坐标 `s=u/W, t=v/H` 重排，并把分母在四角取正后归一化到最小值 ≥ 1/0.95 = 1.0526
  （Q16 下分母 ≥ 69000，16 位倒数字长不溢出），每像素：
  - 分子/分母对 `u` 是线性函数，用“商 + 余数累加”斜坡推进（不随宽度累积误差）；
  - 每像素一次 32 位除法求分母倒数 `inv = round(2^32/den)`，再做 2 次 Q16 乘法；
  - **当分母与 `u` 无关时（如相机 roll=yaw=0 的俯视图）整行只除一次**；
    若 y 分子也与 `u` 无关（典型俯视图）则每像素只剩 1 次乘法 + 1 次写像素。
- **RAM**：库本身没有静态大数组；Keil Map 实测在工程 `REMOVEUNUSED, NOOVERLAY` 下库函数局部变量约占 **~2KB EDATA**
  （`LCV_GetPerspectiveTransform` 的 8x8 增广矩阵占 612B 最大）；栈需求很小。像素缓冲完全由调用者提供。
- **Flash 代码**（C251 V5.60 实测，全功能、未 REMOVEUNUSED）：`litecv_homography.c` 6,431B + `litecv_warp.c` 6,813B = **13,244B**。
  工程已启用 `REMOVEUNUSED`，未用到的函数会被链接器裁掉。
- **精度注意**：C251 默认 `double` 等于 32 位 `float`；四点近共线/近退化的标定会因条件数大而放大误差
  （实测良态四点映射误差约 6e-5 像素；极端随机四点最大约 0.04 像素）。请选择分散良好的标定点。
- 未在实板上测帧率；主机对照不等价于 C251 时序。按每像素 1 次 32 位除法 + 2 次 Q16 乘法估算，具体以实测为准。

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
/* 初始化：计算一次俯视图矩阵（相机高度/角度/ROI 不变时） */
LCV_Camera cam = { ... };
LCV_GroundRoi roi = { ... };
LCV_Image src = { ... }, dst = { ... };
LCV_s32 err = LCV_WarpBirdseye(&src, &dst, &cam, &roi, LCV_INTER_LINEAR, LCV_BORDER_CONSTANT, 0);
if (err != LCV_OK) { /* 调整 pitch/ROI，或检查内参单位 */ }

/* 每帧：只需要重新调用 warp（或上面的预计算 H + LCV_WarpPerspective） */
```

如果以后要求“高度变化时不重算几何”，把 `cam.height` 改掉后重新调用 `LCV_WarpBirdseye` / `LCV_BirdseyeHomography` 即可；
几何计算只做少量 float 运算与 3 组 sin/cos，不在逐像素路径上。
