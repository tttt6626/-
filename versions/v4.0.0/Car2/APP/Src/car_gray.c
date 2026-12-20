#include "car_gray.h"
#include "main.h"

/* 芯路城模块见黑输出高电平；换成见黑输出低电平的模块时填 0 喵 */
#define CAR_GRAY_BLACK_LEVEL 1U
/* 按车头向前时的左到右接 PC0、PC1、PC2、PC3、PC4、PC5、PC8、PC9 喵 */
#define CAR_GRAY_PINS (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | \
                       GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_8 | GPIO_PIN_9)

/* Watch 中 raw 是引脚原始电平，mask 是见黑位。位 0 是最左侧喵 */
volatile uint8_t car_gray_raw;
volatile uint8_t car_gray_mask;
volatile uint8_t car_line_valid;

void CarGray_Init(void)
{
  GPIO_InitTypeDef gray_gpio = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  gray_gpio.Pin = CAR_GRAY_PINS;
  gray_gpio.Mode = GPIO_MODE_INPUT;
  /* 空闲输入拉到不见黑的电平，模块断开时不会把空脚当作有效轨迹喵 */
  gray_gpio.Pull = CAR_GRAY_BLACK_LEVEL ? GPIO_PULLDOWN : GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &gray_gpio);
}

int32_t CarGray_ReadSteering(void)
{
  return CarGray_ReadBranch(0);
}

int32_t CarGray_ReadBranch(int8_t side)
{
  /* 一次读取 GPIOC，保留 PC0～PC5 的位号，再把 PC8、PC9 压到第 6、7 位喵 */
  static const int8_t weights[] = {-7, -5, -3, -1, 1, 3, 5, 7};
  const uint32_t levels = GPIOC->IDR;
  const uint8_t raw = (uint8_t)((levels & 0x3FU) | ((levels >> 2) & 0xC0U));
  const uint8_t mask = CAR_GRAY_BLACK_LEVEL ? raw : (uint8_t)~raw;
  uint8_t chosen = mask;
  int32_t sum = 0;
  int32_t count = 0;

  if (side == CAR_GRAY_PREFER_CENTER && mask != 0U) {
    /* 直行优先采用中心最靠近车头中轴的连续黑线组，不主动选择右侧支路喵 */
    int32_t best = 8;
    for (uint8_t i = 0U; i < 8U;) {
      if (!(mask & (1U << i))) { ++i; continue; }
      const uint8_t first = i;
      uint8_t group = 0U;
      do { group |= (uint8_t)(1U << i); ++i; }
      while (i < 8U && (mask & (1U << i)));
      const int32_t center = (int32_t)first + i - 8;
      const int32_t offset = center < 0 ? -center : center;
      if (offset < best) { best = offset; chosen = group; }
      else if (offset == best) { chosen |= group; }
    }
  } else if (side != 0 && mask != 0U) {
    /* 明确指定左右支路时，只跟对应侧的连续黑线组喵 */
    chosen = 0U;
    for (uint8_t i = 0U; i < 8U; ++i) {
      const uint8_t bit = (uint8_t)(1U << (side < 0 ? i : 7U - i));
      if (mask & bit) { chosen |= bit; }
      else if (chosen) { break; }
    }
    /* 粘成一片的宽图样只在分岔窗口内使用目标侧；八路全黑仍保留为无效喵 */
    if (chosen == mask && mask != 0xFFU && (mask & 0x0FU) && (mask & 0xF0U)) {
      uint8_t width = 0U;
      for (uint8_t i = 0U; i < 8U; ++i) { if (mask & (1U << i)) { ++width; } }
      if (width >= 4U) { chosen &= side < 0 ? 0x0FU : 0xF0U; }
    }
  }

  /* 对选中探头的权重求平均。原始见黑掩码 mask 最左单路为 0x01，最右为 0x80 喵 */
  for (uint8_t index = 0U; index < 8U; ++index)
  {
    if ((chosen & (1U << index)) != 0U)
    {
      sum += weights[index];
      ++count;
    }
  }
  car_gray_raw = raw;
  car_gray_mask = mask;
  /* 选中的 1～5 路见黑视为可跟踪；无目标或整片全黑都会触发丢线处理喵 */
  car_line_valid = (count > 0 && count < 6) ? 1U : 0U;
  return car_line_valid ? 3 * sum / count : 0;
}
