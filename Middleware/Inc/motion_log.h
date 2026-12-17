#ifndef MOTION_LOG_H
#define MOTION_LOG_H

#include <stdint.h>

/*
 * 12 轴动作实时记录模块（供 PD 调参对比目标角度与实际反馈角度）：
 *   - 在 5 ms 控制周期中按 100 Hz（每 10 ms）自动采样，环形缓存最近 500 帧（5.0 s）；
 *   - 每次上位机键盘下发新动作（目标角偏离静站锚点 >= 0.35°）自动开启新会话并实时统计：
 *     每轴 MAE、RMSE、最大正向/负向跟踪误差、最大误差发生时刻及对应目标/实际/扭矩、峰值扭矩；
 *   - 动作停止（目标角稳定 >= 600 ms）、收到 SZ 或触发超扭矩保护时自动冻结缓存，
 *     避免后续静站覆盖刚做完的动作数据，随时可通过 LZ / LD<轴>Z / LDZ 导出分析。
 */
#define MOTION_LOG_AXIS_COUNT            (12U)
#define MOTION_LOG_CAPACITY              (500U)
#define MOTION_LOG_SAMPLE_PERIOD_MS      (10U)
#define MOTION_LOG_START_DELTA_DEG       (0.35f)
#define MOTION_LOG_IDLE_DELTA_DEG        (0.15f)
#define MOTION_LOG_IDLE_FREEZE_MS        (600U)
#define MOTION_LOG_MIN_SAMPLES_TO_FREEZE (20U)

typedef struct {
  uint32_t tick_ms;
  int16_t target_cdeg[MOTION_LOG_AXIS_COUNT]; /* 目标角度，0.01 deg */
  int16_t actual_cdeg[MOTION_LOG_AXIS_COUNT]; /* 实际角度，0.01 deg */
  int16_t torque_mnm[MOTION_LOG_AXIS_COUNT];  /* 电机侧扭矩，0.01 Nm */
} MotionLogSample_t;

typedef struct {
  float sum_abs_err_deg;
  float sum_sq_err_deg2;
  float max_pos_err_deg;     /* max(target - actual) >= 0：目标大于实际（如抬腿滞后） */
  float min_neg_err_deg;     /* min(target - actual) <= 0：实际大于目标（如下沉或过冲） */
  float max_abs_err_deg;
  float worst_target_deg;
  float worst_actual_deg;
  float worst_torque_nm;
  uint32_t worst_rel_ms;     /* 最大误差相对本次动作起点的时刻，ms */
  float max_abs_torque_nm;
} MotionLogAxisStats_t;

typedef struct {
  MotionLogSample_t samples[MOTION_LOG_CAPACITY];
  MotionLogAxisStats_t stats[MOTION_LOG_AXIS_COUNT];
  uint32_t session_id;
  uint32_t start_tick_ms;
  uint32_t last_tick_ms;
  uint32_t last_sample_tick_ms;
  uint32_t total_samples;    /* 本次动作累计采样帧数（可超过 CAPACITY） */
  uint16_t head;             /* 环形缓冲下一写入索引 [0..CAPACITY-1] */
  uint16_t count;            /* 当前缓冲区内有效帧数 [0..CAPACITY] */
  uint16_t idle_ms;          /* 目标角保持静止的累计时长，ms */
  float anchor_target_deg[MOTION_LOG_AXIS_COUNT];
  uint8_t anchor_valid;
  uint8_t recording;         /* 1 = 正在录制当前动作，0 = 空闲或已冻结 */
} MotionLog_t;

void MotionLog_Clear(MotionLog_t *log);
void MotionLog_Freeze(MotionLog_t *log);
void MotionLog_Step(MotionLog_t *log,
                    uint32_t now_ms,
                    uint8_t motion_active,
                    const float target_deg[MOTION_LOG_AXIS_COUNT],
                    const float actual_deg[MOTION_LOG_AXIS_COUNT],
                    const float torque_nm[MOTION_LOG_AXIS_COUNT]);
int MotionLog_GetSample(const MotionLog_t *log,
                        uint16_t chronological_index,
                        MotionLogSample_t *out);
uint32_t MotionLog_DurationMs(const MotionLog_t *log);

#endif
