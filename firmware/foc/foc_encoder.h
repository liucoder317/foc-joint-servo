#ifndef FOC_ENCODER_H
#define FOC_ENCODER_H

#include <stdint.h>
#include <stdbool.h>

/* 编码器每圈计数上限：2^24（单精度 float 精确无损整数上限，保证 [0, 2π) 严格半开且 int32 零偏无溢出） */
#define FOC_ENCODER_MAX_CPR (16777216U)

typedef struct
{
    uint32_t cpr;          // 编码器转一圈的总格数（Counts Per Revolution，单位：格/圈）
    uint8_t pole_pairs;    // 电机极对数（42EM64为4 无量纲）
    int8_t dir;            // 方向符号：+1 正向，-1 反向（用于编码器正方向和电角度正方向相反时取反）
    float speed_lpf_alpha; // 速度一阶低通滤波系数（范围 (0,1]，无量纲：1.0f 表示不滤波）
} FocEncoderCfg_t;

typedef struct
{
    // 自带配置与状态标志
    FocEncoderCfg_t cfg; // 内部保存一份配置副本，后续每次计算不用重复传参
    bool initialized;    // 是否已通过合法初始化
    /* 数格子的账本 */
    uint16_t last_raw_cnt;      /* 上一拍读到的 16 位原始计数值（范围 0~65535，单位：格） */
    int64_t total_counts;       /* 上电以来带方向的累计总格数（多圈不溢出，单位：格） */
    int64_t last_speed_counts;  /* 上一次测速时记下的总格数，用于计算测速周期增量（单位：格） */
    int32_t zero_offset_counts; /* 零点偏移格数，上电对齐电角度零点时记录（单位：格） */

    /* 对外输出的实时结果 */
    float mech_angle_rad;  /* 当前机械角度（归一化到 [0, 2π)，单位：rad） */
    float elec_angle_rad;  /* 当前电角度（给 Park/反 Park 用，归一化到 [0, 2π)，单位：rad） */
    float speed_raw_rad_s; /* 滤波前的原始机械角速度（调试对比用，单位：rad/s） */
    float speed_rad_s;     /* 一阶低通滤波后的机械角速度（喂给速度环 PI 用，单位：rad/s） */

    /* 软 M/T 测速配置与状态（20 kHz 边沿记账纯整数零浮点，1 kHz 慢环执行浮点换算与超时清零） */
    bool mt_configured;                /* 是否已通过 FOC_Encoder_ConfigMt 完成合法配置 */
    bool mt_anchor_valid;              /* 是否已建立有效 M/T 测速锚点（停机超时或复位后为 false） */
    bool mt_edge_seen;                 /* 自当前锚点以来是否已捕获到至少一次脉冲边沿 */
    bool mt_timed_out;                 /* 快环是否已触发整数拍超时断档（慢环结算清 raw/LPF 后消费） */
    uint32_t mt_timeout_ticks;         /* 无脉冲断档归零超时阈值（单位：快环拍，须 >= 1，如 1000=50 ms） */
    uint32_t mt_max_dt_ticks;          /* 单次快环采样允许的最大跨拍数（单位：拍，须满足 1 <= max_dt <= timeout） */
    int64_t mt_anchor_counts;          /* 当前测速锚点处的累计总格数（单位：格） */
    int64_t mt_last_edge_counts;       /* 最近一次脉冲边沿处的累计总格数（单位：格） */
    uint32_t mt_ticks_since_anchor;    /* 距当前锚点累计经过的快环拍数（饱和至 UINT32_MAX，单位：拍） */
    uint32_t mt_edge_interval_ticks;   /* 锚点到最近一次边沿的精确快环拍数（单位：拍） */
    uint32_t mt_ticks_since_last_edge; /* 距最近一次边沿已静默的快环拍数（饱和至 UINT32_MAX，单位：拍） */

    /* 20 kHz 快环角度换算预计算缓存（结构体尾追加，保持旧 API 源码兼容） */
    uint32_t cpr_mask;    /* 当 cfg.cpr 为 2 的幂时为 cfg.cpr - 1，否则为 0 */
    bool cpr_is_pow2;     /* cfg.cpr 是否为 2 的幂（命中时走无除法位掩码快路径） */
    float inv_cpr_two_pi; /* 2π / cfg.cpr，供 2 的幂快路径以单精度乘法替代浮点除法 */
} FocEncoder_t;

/**
 * @brief  校验编码器配置并初始化状态（上电初始化时调用）
 * @param  enc           编码器运行状态结构体指针
 * @param  cfg           编码器固定硬件配置参数指针（须满足 1 <= cfg->cpr <= FOC_ENCODER_MAX_CPR）
 * @param  init_raw_cnt  上电初始 16 位原始计数值（范围 0~65535，单位：格）
 * @return true 表示配置合法且初始化成功，false 表示参数非法
 */
bool FOC_Encoder_Init(FocEncoder_t *enc, const FocEncoderCfg_t *cfg, uint16_t init_raw_cnt);

/**
 * @brief  软复位编码器转速与计数基线（故障复位或重启时调用，保留配置与零点偏移）
 * @param  enc      编码器运行状态结构体指针
 * @param  raw_cnt  当前 16 位原始计数值（范围 0~65535，单位：格）
 */
void FOC_Encoder_Reset(FocEncoder_t *enc, uint16_t raw_cnt);

/**
 * @brief  将当前位置标定为电角度零点（d 轴强拖对齐停稳后调用）
 * @param  enc  编码器运行状态结构体指针
 */
void FOC_Encoder_SetZero(FocEncoder_t *enc);

/**
 * @brief  读取 4096 格/圈编码器相对电零位的单圈机械计数
 * @note   调用方须保证传入的 enc 为同一拍一致快照；非 4096 CPR 或未初始化时返回 0。
 * @param  enc  已初始化的编码器运行状态只读指针
 * @return 归一化单圈机械计数，范围 [0, 4095]，单位：格
 */
uint16_t FOC_Encoder_GetMechCounts(const FocEncoder_t *enc);

/**
 * @brief  更新机械角度与电角度（20 kHz 快环每拍调用，自动处理 16 位回绕）
 * @param  enc      编码器运行状态结构体指针
 * @param  raw_cnt  当前 16 位原始计数值（范围 0~65535，单位：格）
 * @return true 表示更新成功，false 表示未初始化或指针非法
 */
bool FOC_Encoder_UpdateAngle(FocEncoder_t *enc, uint16_t raw_cnt);

/**
 * @brief  M 法计算机械角速度并执行一阶低通滤波（1 kHz 慢环每拍调用）
 * @param  enc   编码器运行状态结构体指针
 * @param  dt_s  测速采样周期（单位：s，1 kHz 下为 1e-3 s）
 * @return true 表示更新成功，false 表示未初始化或 dt_s 非法
 */
bool FOC_Encoder_UpdateSpeed(FocEncoder_t *enc, float dt_s);

/**
 * @brief  注入标定好的电角度零点偏移并立即刷新角度（冷启动无动作种子后调用）
 * @param  enc            编码器运行状态结构体指针
 * @param  offset_counts  乘 dir 后的零点偏移格数（须满足 0 <= offset_counts < cfg.cpr）
 * @return true 表示注入并刷新成功，false 表示指针非法、未初始化或偏移越界
 */
bool FOC_Encoder_SetZeroOffset(FocEncoder_t *enc, int32_t offset_counts);

/**
 * @brief  带单拍跳变保护的角度更新（20 kHz 快环每拍调用，自动处理 16 位回绕）
 * @param  enc        编码器运行状态结构体指针
 * @param  raw_cnt    当前 16 位原始计数值（范围 0~65535，单位：格）
 * @param  max_delta  单拍允许的最大原始步长（须满足 1 <= max_delta <= 32767，M4.2 取 64）
 * @return true 表示本拍正常落账并刷新角度；false 表示参数非法或发生单拍跳变（已拒收，不修改状态）
 */
bool FOC_Encoder_UpdateAngleChecked(FocEncoder_t *enc, uint16_t raw_cnt, uint16_t max_delta);

/**
 * @brief  跨零环形均值与展开跨度计算（供冷启动 15 ms 静止窗与电零位正反合并使用）
 * @param  samples   输入采样数组指针（每项须满足 samples[k] < modulus）
 * @param  count     采样帧数（须 >= 1）
 * @param  modulus   满量程偶数模数（范围 [2, 65536]，如 4096 或 65536）
 * @param  out_mean  输出归一化环形均值（范围 [0, modulus - 1]）
 * @param  out_span  可选输出展开极差 max(d) - min(d)（可传 NULL）
 * @return true 表示计算成功，false 表示入参非法或样本越界
 */
bool FOC_Encoder_CircularMean(const uint16_t *samples,
                              uint32_t count,
                              uint32_t modulus,
                              uint16_t *out_mean,
                              uint32_t *out_span);

/**
 * @brief  按 KTH7823 规格书 §3.6 计算 12 位角度的 CRC-4/ITU 校验码（逐字节位反转）
 * @param  angle_12bit  12 位角度值（高 4 位会被掩码屏蔽，仅取低 12 位）
 * @return 4 位 CRC-4 校验码（范围 0x0~0xF；原厂向量 0x0FF->0x2，0x3EB->0x7）
 */
uint8_t FOC_Encoder_Crc4Itu(uint16_t angle_12bit);

/**
 * @brief  配置软 M/T 测速整数拍参数并重置测速运行态（须在 FOC_Encoder_Init 之后调用）
 * @param  enc            编码器运行状态结构体指针
 * @param  timeout_ticks  无脉冲超时断档拍数（单位：快环拍，须 >= 1，如 20 kHz 下 1000 对应精确 50 ms）
 * @param  max_dt_ticks   单次快环采样允许的最大跨拍数（单位：拍，须满足 1 <= max_dt_ticks <= timeout_ticks）
 * @return true 表示配置合法并已清零测速运行态；false 表示参数非法（不修改任何状态）
 */
bool FOC_Encoder_ConfigMt(FocEncoder_t *enc, uint32_t timeout_ticks, uint32_t max_dt_ticks);

/**
 * @brief  仅清零测速与软 M/T 运行状态（保留累计位置、机械/电角度、零点偏移与 M/T 配置参数）
 * @param  enc  编码器运行状态结构体指针
 */
void FOC_Encoder_ResetSpeedState(FocEncoder_t *enc);

/**
 * @brief  带单拍跳变与断档上限校验的角度更新，并执行纯整数软 M/T 边沿记账（20 kHz 快环每拍调用）
 * @note   软 M/T 边沿记账路径纯整数零浮点（角度刷新仍照旧计算机械/电角度浮点值）；
 *         dt_ticks 为距上次成功接收 ABZ 样本的快环拍数（正常 1，漏采 1 拍传 2）；
 *         覆盖旧静默前先判 next_idle >= mt_timeout_ticks：命中则置 mt_timed_out=true，
 *         同拍若有新边沿仅以该边沿重锚（mt_edge_seen=false），不拿停机前旧锚点估速；
 *         饱和加法须先判余量防 32 位回绕；任一校验失败返回 false 且状态完全不变。
 * @param  enc        编码器运行状态结构体指针（须已完成 Init 与 ConfigMt）
 * @param  raw_cnt    当前 16 位原始计数值（范围 0~65535，单位：格）
 * @param  max_delta  单拍允许的最大原始步长（须满足 1 <= max_delta <= 32767）
 * @param  dt_ticks   距上次成功采样的快环拍数（须满足 1 <= dt_ticks <= enc->mt_max_dt_ticks）
 * @return true 表示正常落账并刷新角度与 M/T 状态；false 表示参数非法、断档超限或单拍跳变
 */
bool FOC_Encoder_UpdateAngleCheckedMt(FocEncoder_t *enc,
                                      uint16_t raw_cnt,
                                      uint16_t max_delta,
                                      uint32_t dt_ticks);

/**
 * @brief  软 M/T 计算机械角速度并执行一阶低通滤波（1 kHz 慢环每拍调用）
 * @note   若快环已置 mt_timed_out=true：清零 speed_raw_rad_s 与 speed_rad_s（LPF），若同窗重锚后
 *         又捕获到新边沿则以 0.0f 为 LPF 初值计算新速度；
 *         若 mt_edge_seen && mt_edge_interval_ticks == UINT32_MAX（拍数已饱和）：清零 speed_raw_rad_s
 *         与 speed_rad_s，并推进锚点到 mt_last_edge_counts 后返回 true；
 *         有新边沿时按真实边沿间隔换算，并对末次边沿距今静默拍施加 1/T 上界同号截断后推进锚点
 *         （mt_ticks_since_anchor = mt_ticks_since_last_edge，不丢跨窗余拍）；
 *         无新边沿时按距锚点静默拍施加 1/T 上界同号衰减；
 *         提交前须确认分母非零且所有中间量均为有限数，失败返回 false 且不留半更新。
 * @param  enc        编码器运行状态结构体指针（须已完成 Init 与 ConfigMt）
 * @param  fast_ts_s  快环单拍时间步长（单位：s，20 kHz 下为 50e-6 s，须 > 0）
 * @return true 表示更新成功；false 表示未初始化/未配置、参数非法或中间量非有限
 */
bool FOC_Encoder_UpdateSpeedMt(FocEncoder_t *enc, float fast_ts_s);
#endif /* FOC_ENCODER_H */
