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

/* 一次计算电角度 theta_rad（单位 rad）的正余弦值 */
FocSinCos_t FOC_SinCos(float theta_rad);

/* 等幅值 Clarke 变换（ia + ib + ic = 0）：三相静止 -> 两相静止 */
FocAlphaBeta_t FOC_Clarke(float ia, float ib);

/* Park 变换：两相静止 (alpha-beta) -> 两相旋转 (d-q) */
FocDQ_t FOC_Park(FocAlphaBeta_t ab, FocSinCos_t sc);

/* 反 Park 变换：两相旋转 (d-q) -> 两相静止 (alpha-beta) */
FocAlphaBeta_t FOC_InvPark(FocDQ_t dq, FocSinCos_t sc);

#endif /* FOC_TRANSFORM_H */
