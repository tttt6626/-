#ifndef RACE_CUES_H
#define RACE_CUES_H

#include "race_io.h"

/* 仅由调度器包含：提醒按毫秒推进，不阻塞循迹、测距或无线心跳喵 */
enum { CUE_READY, CUE_START, CUE_POINT, CUE_STAGE, CUE_DONE, CUE_FAULT };
static uint8_t cue_pending, cue_active;
static uint32_t cue_started_at;
static uint32_t cue_seen_points;

static void Cue_Reset(void)
{
  cue_pending = cue_active = 0U;
  cue_seen_points = 0U;
  RaceIO_Signal(0U);
}

static void Cue_Post(uint8_t cue)
{
  /* 结束事件清除在途提醒，防止停车后还播放上一段的点位提示喵 */
  if (cue >= CUE_DONE) { cue_active = cue_pending = 0U; }
  cue_pending |= (uint8_t)(1U << cue);
}

static void Cue_At(uint8_t index, int32_t distance, int32_t threshold, uint8_t cue)
{
  const uint32_t bit = 1UL << index;
  /* 按本次任务累计里程跨过阈值触发一次，抖动或回退不重复鸣响喵 */
  if (distance >= threshold && !(cue_seen_points & bit)) {
    cue_seen_points |= bit;
    Cue_Post(cue);
  }
}

static void Cue_Update(uint32_t now, uint8_t tracking)
{
  static const uint8_t pulses[] = {1, 1, 2, 1, 1, 3};
  static const uint16_t on_ms[] = {60, 160, 80, 90, 380, 90};
  const uint32_t gap_ms = 90U;
  if (cue_active) {
    const uint8_t i = cue_active - 1U;
    if (now - cue_started_at >= (on_ms[i] + gap_ms) * pulses[i]) { cue_active = 0U; }
  }
  if (!cue_active) {
    for (uint8_t i = CUE_FAULT + 1U; i > 0U; --i) {
      const uint8_t bit = (uint8_t)(1U << (i - 1U));
      if (cue_pending & bit) {
        cue_pending &= (uint8_t)~bit;
        cue_active = i;
        cue_started_at = now;
        break;
      }
    }
  }
  if (cue_active) {
    const uint8_t i = cue_active - 1U;
    RaceIO_Signal((now - cue_started_at) % (on_ms[i] + gap_ms) < on_ms[i]);
  } else { RaceIO_SetIndicators(tracking, 0U); }
}

#endif
