#ifndef FOC_TRANSFORM_H
#define FOC_TRANSFORM_H

/* 两相静止坐标系 (alpha-beta) 物理量，单位：A 或 V */
typedef struct
{
    float alpha;
    float beta;
} FocAlphaBeta_t;

/* 两相旋转坐标系 (d-q) 物理量：d 轴对齐转子磁链，q 轴超前 90 度产生转矩 */
typedef struct
{
    float d;
    float q;
} FocDQ_t;

/* 同一电角度的 sin/cos 缓存，供单周期内 Park 与反 Park 复用 */
typedef struct
{
    float sin_val;
    float cos_val;
} FocSinCos_t;

/**
 * @brief  一次计算电角度的正余弦值供单周期 Park 与反 Park 复用（20 kHz 快环调用）
 * @param  theta_rad  电角度，单位：rad（[-64, 64] rad 内走多项式快路径，超出或非有限值回退标准库）
 * @return 包含 sin_val 与 cos_val 的结构体（无量纲）
 */
FocSinCos_t FOC_SinCos(float theta_rad);

/**
 * @brief  等幅值 Clarke 变换：将三相静止电流投影到两相静止坐标系（alpha-beta）
 * @note   基于三相平衡假设 ia + ib + ic = 0，由两相采样直接化简得到 beta = (ia + 2*ib) / sqrt(3)。
 * @param  ia  U 相电流，单位：A
 * @param  ib  V 相电流，单位：A
 * @return 两相静止坐标系电流（alpha-beta），单位：A
 */
FocAlphaBeta_t FOC_Clarke(float ia, float ib);

/**
 * @brief  Park 变换：将两相静止坐标系（alpha-beta）投影到同步旋转坐标系（d-q）
 * @param  ab  两相静止坐标系物理量，单位：A 或 V
 * @param  sc  当前电角度的 sin/cos 缓存（无量纲）
 * @return 两相旋转坐标系物理量（d-q），与输入同单位
 */
FocDQ_t FOC_Park(FocAlphaBeta_t ab, FocSinCos_t sc);

/**
 * @brief  反 Park 变换：将同步旋转坐标系（d-q）还原至两相静止坐标系（alpha-beta）
 * @param  dq  两相旋转坐标系物理量，单位：V 或 A
 * @param  sc  当前电角度的 sin/cos 缓存（无量纲）
 * @return 两相静止坐标系物理量（alpha-beta），与输入同单位
 */
FocAlphaBeta_t FOC_InvPark(FocDQ_t dq, FocSinCos_t sc);

#endif /* FOC_TRANSFORM_H */
