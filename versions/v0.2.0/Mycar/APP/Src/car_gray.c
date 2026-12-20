#include "car_gray.h"
#include "main.h"

/* 我用的芯路城模块见黑输出高电平。换成见黑输出低电平的模块时，我在这里填 0 喵 */
#define CAR_GRAY_BLACK_LEVEL 1U
/* 我按车头向前时的左到右接 PC0、PC1、PC2、PC3、PC4、PC5、PC8、PC9 喵 */
#define CAR_GRAY_PINS (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | \
                       GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_8 | GPIO_PIN_9)

/* 我在 Watch 中用 raw 看引脚原始电平，用 mask 看哪一路见黑。位 0 是最左侧喵 */
volatile uint8_t car_gray_raw;
volatile uint8_t car_gray_mask;
volatile uint8_t car_line_valid;

void CarGray_Init(void)
{
  GPIO_InitTypeDef gray_gpio = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  gray_gpio.Pin = CAR_GRAY_PINS;
  gray_gpio.Mode = GPIO_MODE_INPUT;
  /* 我把空闲输入拉到不见黑的电平。模块断开时，空脚不会被当作有效轨迹喵 */
  gray_gpio.Pull = CAR_GRAY_BLACK_LEVEL ? GPIO_PULLDOWN : GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &gray_gpio);
}

int32_t CarGray_ReadSteering(void)
{
  /* 我一次读取 GPIOC，保留 PC0～PC5 的位号，再把 PC8、PC9 压到第 6、7 位喵 */
  static const int8_t weights[] = {-7, -5, -3, -1, 1, 3, 5, 7};
  const uint32_t levels = GPIOC->IDR;
  const uint8_t raw = (uint8_t)((levels & 0x3FU) | ((levels >> 2) & 0xC0U));
  const uint8_t mask = CAR_GRAY_BLACK_LEVEL ? raw : (uint8_t)~raw;
  int32_t sum = 0;
  int32_t count = 0;

  /* 我对见黑探头的权重求平均。比如最左侧单独见黑时 mask 为 0x01，最右侧为 0x80 喵 */
  for (uint8_t index = 0U; index < 8U; ++index)
  {
    if ((mask & (1U << index)) != 0U)
    {
      sum += weights[index];
      ++count;
    }
  }
  car_gray_raw = raw;
  car_gray_mask = mask;
  /* 我只把 1～5 路见黑作为可跟踪的窄线。全白或大面积见黑都会触发丢线处理喵 */
  car_line_valid = (count > 0 && count < 6) ? 1U : 0U;
  return car_line_valid ? 3 * sum / count : 0;
}
