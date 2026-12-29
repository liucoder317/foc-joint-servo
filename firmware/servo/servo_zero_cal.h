#ifndef SERVO_ZERO_CAL_H
#define SERVO_ZERO_CAL_H

#include <stdbool.h>
#include <stdint.h>

/* 电零位自动标定状态（数值即 g_servo.zero_cal_state） */
typedef enum
{
    ZCAL_ST_IDLE = 0,   /* 未运行 */
    ZCAL_ST_START,      /* 已请求开波，等待 STATIC_VEC 进入 RUNNING */
    ZCAL_ST_PREPOS_NEG, /* 矢量停在 -30° 电角静置 */
    ZCAL_ST_RAMP_NEG,   /* -30° -> 0° 斜坡 */
    ZCAL_ST_HOLD_NEG,   /* 0° 保持，记录负侧锁定位置 */
    ZCAL_ST_PREPOS_POS, /* 矢量停在 +30° 电角静置 */
    ZCAL_ST_RAMP_POS,   /* +30° -> 0° 斜坡 */
    ZCAL_ST_HOLD_POS,   /* 0° 保持，记录正侧锁定位置并做方向/位移/两侧差校验 */
    ZCAL_ST_RELEASE,    /* 已请求封波，等待 MOE=0 后静置 */
    ZCAL_ST_SAMPLE,     /* 封波态采 SPI + ABZ 快照 */
    ZCAL_ST_DONE,       /* 成功：零位已写入运行期编码器 */
    ZCAL_ST_FAIL        /* 失败：原因见错误码，旧零位已撤销不自动沿用 */
} ServoZeroCalState_t;

/* 电零位标定错误码（数值即 g_servo.zero_cal_err） */
typedef enum
{
    ZCAL_ERR_NONE = 0,
    ZCAL_ERR_START_GATE,  /* 启动条件不满足（非 IDLE / 有故障 / 已置开波 / 编码器未初始化 / 正在导出） */
    ZCAL_ERR_ABORTED,     /* 用户写 zero_cal_cmd = 2 中止 */
    ZCAL_ERR_FAULT,       /* 标定中出现故障锁存 */
    ZCAL_ERR_NOT_RUNNING, /* 开波超时，或标定中被外部封波 */
    ZCAL_ERR_NOT_SETTLED, /* 0° 保持段末尾转子仍在动 */
    ZCAL_ERR_DIR,         /* 斜坡位移方向与电角递增方向相反（相序或 BOARD_ENC_ABZ_DIR 不符） */
    ZCAL_ERR_TRAVEL,      /* 斜坡位移量超出 [MIN, MAX]（卡死 / 极对数不符 / 电压不足） */
    ZCAL_ERR_SPREAD,      /* 两侧锁定位置差过大（摩擦或负载过大） */
    ZCAL_ERR_SPI,         /* 封波态 SPI 读帧失败 */
    ZCAL_ERR_SAMPLE_SPAN, /* 折算后快照极差过大（SPI 与 ABZ 不一致或转子仍在动） */
    ZCAL_ERR_APPLY        /* 写入运行期零位被拒（MOE 未关或偏移越界） */
} ServoZeroCalErr_t;

/* 主循环每 1 ms 提供给标定状态机的输入 */
typedef struct
{
    bool running; /* 1=RUNNING 且锁存生效模式为 STATIC_VEC */
    bool fault;   /* 1=有故障锁存或待复位请求 */
} ServoZeroCalIn_t;

/* 标定状态机每 1 ms 输出的 STATIC_VEC 指令 */
typedef struct
{
    uint8_t pwm_enable; /* 期望开波请求（1=开波，0=封波） */
    float vd_v;         /* 矢量电压 (V) */
    float theta_rad;    /* 矢量电角度 (rad) */
} ServoZeroCalOut_t;

/* 标定结果与过程量 */
typedef struct
{
    uint8_t state;         /* ServoZeroCalState_t */
    uint8_t err;           /* ServoZeroCalErr_t */
    uint16_t offset_abz;   /* 乘 BOARD_ENC_ABZ_DIR 后的电零位偏移 [0, 4095] (格)，回填 BOARD_ENC_ZERO_ABZ */
    uint16_t spi_at_lock;  /* 折算到锁定点的 SPI 原始角 (计数)，回填 BOARD_ENC_ZERO_SPI_RAW */
    uint32_t span_spi;     /* 折算后快照极差 (SPI 计数) */
    int16_t travel_neg;    /* 负侧斜坡位移（乘 DIR 后，格），正常约 +85 */
    int16_t travel_pos;    /* 正侧斜坡位移（乘 DIR 后，格），正常约 -85 */
    int16_t spread_abz;    /* 正侧锁定位置减负侧锁定位置（原始计数，格） */
    uint16_t abz_lock;     /* 两侧锁定位置中点（原始 ABZ 计数） */
    uint32_t epoch;        /* 本次标定代际号（每次成功启动递增，防跨轮结果混淆） */
} ServoZeroCalResult_t;

/**
 * @brief  清零电零位自动标定全部状态与代际计数（上电初始化调用）
 */
void Servo_ZeroCal_Init(void);

/**
 * @brief  启动一次双向逼近电零位标定并先撤销旧运行期零位（主循环 IDLE 态调用）
 * @note   拒绝 0/负/非有限电压、开波态、故障态或硬件 Break 挂起；失败时置 ZCAL_ST_FAIL。
 * @param  vd_v  标定静态矢量电压幅值，单位：V（须 > 0，超过 BOARD_STATIC_MAX_V 时截断至上限）
 * @return true 表示成功撤销旧零位并进入 ZCAL_ST_START；false 表示前置门禁未通过
 */
bool Servo_ZeroCal_Start(float vd_v);

/**
 * @brief  记录一次启动门禁拒绝（保留当前代际号，置状态为 ZCAL_ST_FAIL 且错误码为 ZCAL_ERR_START_GATE）
 */
void Servo_ZeroCal_RejectStart(void);

/**
 * @brief  请求中止当前进行中的标定，由下一次 1 ms 步进转入 ZCAL_ST_FAIL 并输出封波
 */
void Servo_ZeroCal_Abort(void);

/**
 * @brief  查询电零位标定状态机是否处于 START..SAMPLE 活跃运行阶段
 * @return true 表示正在执行标定；false 表示处于 IDLE / DONE / FAIL
 */
bool Servo_ZeroCal_IsActive(void);

/**
 * @brief  推进电零位标定状态机 1 ms（主循环非阻塞调用，零 HAL）
 * @note   中止或故障优先，当拍立即清零 out 输出封波；非活跃态同样输出全零封波指令。
 * @param  in   当前运行态（STATIC_VEC 开波中）与故障标志输入快照
 * @param  out  输出本拍期望开波标志、STATIC_VEC 电压(V)与电角度(rad)结构体指针
 */
void Servo_ZeroCal_Step1ms(const ServoZeroCalIn_t *in, ServoZeroCalOut_t *out);

/**
 * @brief  拷贝当前电零位标定状态、错误码与全部过程/结果量快照
 * @param  out  输出标定结果结构体指针（NULL 时直接忽略）
 */
void Servo_ZeroCal_GetResult(ServoZeroCalResult_t *out);

/**
 * @brief  由封波态快照求电零位偏移（纯函数，供单测直接覆盖）
 * @param  spi_raw      n 帧 SPI 原始角
 * @param  abz_cnt      与每帧 SPI 同时刻的原始 ABZ 计数
 * @param  n            帧数 (1..BOARD_ZCAL_SAMPLES)
 * @param  abz_lock     锁定点原始 ABZ 计数
 * @param  out_spi_lock 折算到锁定点的 SPI 环形均值
 * @param  out_offset   乘 DIR 后的零位偏移 [0, BOARD_ENC_CPR)
 * @param  out_span     折算后快照展开极差 (SPI 计数)
 * @return true 表示计算成功；入参非法时 false（不校验极差门槛，由调用方判定）
 */
bool Servo_ZeroCal_CalcOffset(const uint16_t *spi_raw,
                              const uint16_t *abz_cnt,
                              uint32_t n,
                              uint16_t abz_lock,
                              uint16_t *out_spi_lock,
                              int32_t *out_offset,
                              uint32_t *out_span);

#endif /* SERVO_ZERO_CAL_H */
