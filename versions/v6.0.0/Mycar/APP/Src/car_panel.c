#include "main.h"
#include "car_panel.h"
#include "car_control.h"

/* 我用这个文件管理 OLED 和两个按键。它们分别使用 I2C1 和 GPIOC 喵 */

#define OLED_WIDTH 128U
#define OLED_PAGES 8U
#define OLED_CHUNK 16U
#define MODE_GLYPH_WIDTH 16U
#define MODE_GLYPH_COUNT 4U
#define OLED_TIMEOUT_MS 20U
#define OLED_POWER_UP_MS 100U
#define OLED_RETRY_MS 1000U
/* 我等模式键电平稳定满 25 ms 才触发一次，所以长按只切换一档喵 */
#define KEY_DEBOUNCE_MS 25U

typedef struct
{
  uint16_t pin;
  GPIO_PinState sampled;
  GPIO_PinState stable;
  uint32_t changed_at;
} PanelKey;

static I2C_HandleTypeDef panel_i2c;
static uint16_t oled_address;
/* 我在 Keil Watch 查看 OLED 状态：0 等待，1 I2C 初始化失败，2 总线有低电平，
 * 3 地址探测失败，4 命令或数据发送失败，5 初始化成功喵 */
volatile uint8_t car_oled_status;
/* 我保留七位地址供 Watch 查看。总线电平位 0 对应 PB8/SCL，位 1 对应 PB9/SDA 喵 */
volatile uint8_t car_oled_address;
volatile uint8_t car_oled_bus_levels;
/* 我分别记录两个候选地址的探测返回值，0xFF 表示尚未探测喵 */
volatile uint8_t car_oled_probe_3c = 0xFFU;
volatile uint8_t car_oled_probe_3d = 0xFFU;
/* 我用阶段码定位写屏故障：1 初始化命令，2 定位，3 写数据，4 开屏命令喵 */
volatile uint8_t car_oled_stage;
volatile uint8_t car_oled_hal_status;
volatile uint32_t car_oled_i2c_error;
volatile uint8_t car_key_select_level = 1U;
/* 我沿用原来的 Watch 变量名，现在记录 PC7 停车键，按下读到 0 喵 */
volatile uint8_t car_key_start_level = 1U;
static uint8_t shown_active = 0xFFU;
static uint32_t last_telemetry_at;
static uint32_t last_counts_at;
static int32_t shown_counts[3];
static uint8_t counts_shown, counts_side;
static uint32_t oled_last_attempt_at;
static uint32_t oled_retry_delay = OLED_POWER_UP_MS;
static PanelKey select_key = { GPIO_PIN_6, GPIO_PIN_SET, GPIO_PIN_SET, 0U };
static PanelKey overtake_key = { GPIO_PIN_10, GPIO_PIN_SET, GPIO_PIN_SET, 0U };
static PanelKey intercept_key = { GPIO_PIN_11, GPIO_PIN_SET, GPIO_PIN_SET, 0U };

static const uint8_t letters[26][5] = {
  {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36},
  {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x22,0x1C},
  {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
  {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F},
  {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01},
  {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
  {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F},
  {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06},
  {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
  {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01},
  {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F},
  {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
  {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}
};

static const uint8_t digits[10][5] = {
  {0x3E,0x51,0x49,0x45,0x3E}, {0,0x42,0x7F,0x40,0}, {0x42,0x61,0x51,0x49,0x46},
  {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
  {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03}, {0x36,0x49,0x49,0x49,0x36},
  {0x06,0x49,0x49,0x29,0x1E}
};

/* 字模按直、行、循、迹、模、式、变、速排列，每个字上下两页，每页 16 列喵 */
static const uint8_t mode_glyphs[][2][MODE_GLYPH_WIDTH] = {
  { /* 直喵 */
    {0x00,0x04,0x04,0xF4,0xF4,0x54,0x54,0x5F,0x57,0x54,0x54,0xF4,0xF4,0x04,0x00,0x00},
    {0x00,0x20,0x20,0x3F,0x3F,0x29,0x29,0x29,0x29,0x29,0x29,0x3F,0x3F,0x20,0x20,0x00}
  },
  { /* 行喵 */
    {0x00,0x18,0x8C,0xE7,0x31,0x10,0x20,0x22,0x22,0x22,0x22,0xE2,0x22,0x22,0x20,0x00},
    {0x00,0x03,0x01,0x7F,0x00,0x00,0x00,0x00,0x00,0x20,0x60,0x3F,0x00,0x00,0x00,0x00}
  },
  { /* 循喵 */
    {0x00,0x98,0xCC,0xEF,0x11,0x00,0xFE,0x0A,0xCA,0x4A,0x7E,0x4E,0x4B,0xC9,0x08,0x00},
    {0x00,0x01,0x00,0x3F,0x20,0x3C,0x03,0x00,0x3F,0x15,0x15,0x15,0x15,0x3F,0x00,0x00}
  },
  { /* 迹喵 */
    {0x00,0x40,0xCE,0xCC,0x00,0xC8,0x68,0x08,0xF9,0x0F,0x08,0xF8,0x48,0xE8,0x88,0x00},
    {0x00,0x30,0x1F,0x1F,0x11,0x31,0x2C,0x27,0x21,0x28,0x28,0x2F,0x20,0x20,0x21,0x00}
  },
  { /* 模喵 */
    {0x00,0x08,0xC8,0xFF,0x48,0x88,0x02,0xF2,0x57,0x57,0x52,0x57,0x57,0xF2,0x02,0x00},
    {0x00,0x03,0x01,0x3F,0x00,0x21,0x24,0x25,0x15,0x1D,0x07,0x0D,0x15,0x25,0x64,0x20}
  },
  { /* 式喵 */
    {0x00,0x08,0x88,0x88,0x88,0x88,0x88,0x88,0x1F,0xFF,0x08,0x0A,0x0E,0x08,0x08,0x00},
    {0x00,0x10,0x30,0x10,0x1F,0x1F,0x08,0x08,0x08,0x01,0x0F,0x18,0x30,0x20,0x38,0x00}
  },
  { /* 变喵 */
    {0x00,0x44,0x6C,0x34,0x04,0x04,0xFC,0x07,0x06,0xFC,0x04,0x14,0x34,0x64,0x44,0x00},
    {0x00,0x20,0x61,0x21,0x21,0x27,0x1D,0x19,0x19,0x1D,0x27,0x23,0x21,0x20,0x20,0x00}
  },
  { /* 速喵 */
    {0x00,0x40,0xC6,0xCC,0x00,0x86,0xF6,0x96,0x96,0xFF,0x96,0x96,0x96,0xF6,0x06,0x00},
    {0x20,0x60,0x1F,0x1F,0x10,0x28,0x24,0x22,0x21,0x2F,0x20,0x23,0x22,0x24,0x24,0x00}
  },
  { /* 超喵 */
    {0x00,0x20,0x24,0x24,0xFF,0xE4,0x24,0x20,0x62,0xB2,0x8E,0xE2,0xA2,0xBE,0x06,0x00},
    {0x00,0x38,0x0F,0x08,0x1F,0x3F,0x21,0x23,0x20,0x2F,0x28,0x28,0x28,0x2F,0x20,0x00}
  },
  { /* 领喵 */
    {0x00,0xA0,0x98,0xAC,0xF3,0x84,0x88,0x92,0xF2,0x12,0x1E,0xD6,0x12,0xF2,0xF2,0x00},
    {0x00,0x00,0x0C,0x08,0x1C,0x36,0x01,0x20,0x27,0x10,0x18,0x17,0x18,0x37,0x27,0x00}
  },
  { /* 迫喵 */
    {0x00,0x20,0x23,0xE6,0x04,0x00,0xFC,0xFC,0x44,0x47,0x45,0x44,0x44,0xFC,0x00,0x00},
    {0x00,0x30,0x18,0x0F,0x18,0x30,0x27,0x27,0x24,0x24,0x24,0x24,0x24,0x27,0x20,0x00}
  },
  { /* 近喵 */
    {0x00,0x40,0x42,0xC6,0x0C,0x00,0x00,0xFE,0x22,0x22,0x22,0xE2,0x22,0x23,0x20,0x00},
    {0x00,0x20,0x30,0x1F,0x10,0x10,0x2E,0x23,0x20,0x20,0x20,0x2F,0x20,0x20,0x20,0x00}
  },
  { /* 逼喵 */
    {0x00,0x20,0xE7,0xE4,0x00,0xC1,0x5D,0x55,0x55,0xD5,0x55,0x55,0x5D,0xDD,0x01,0x00},
    {0x00,0x20,0x1F,0x1F,0x10,0x2F,0x2A,0x2A,0x2A,0x2F,0x2A,0x2A,0x2A,0x2F,0x20,0x00}
  },
  { /* 停喵 */
    {0x00,0x60,0x18,0xFF,0x01,0x82,0xBA,0xAA,0xAA,0xAB,0xAB,0xAA,0xBA,0x82,0x82,0x00},
    {0x00,0x00,0x00,0x3F,0x00,0x01,0x02,0x02,0x62,0x22,0x3E,0x02,0x02,0x02,0x01,0x00}
  }
};

static HAL_StatusTypeDef Oled_Write(uint8_t *bytes, uint16_t length)
{
  const HAL_StatusTypeDef result = HAL_I2C_Master_Transmit(
      &panel_i2c, oled_address, bytes, length, OLED_TIMEOUT_MS);
  if (result != HAL_OK)
  {
    car_oled_hal_status = (uint8_t)result;
    car_oled_i2c_error = HAL_I2C_GetError(&panel_i2c);
  }
  return result;
}

static HAL_StatusTypeDef Oled_WritePage(uint8_t page, const uint8_t *pixels)
{
  /* 我先定位到列 0，再每包写 16 列，直到写完这一页。每页覆盖八行像素喵 */
  uint8_t position[] = {0x00, (uint8_t)(0xB0U | page), 0x00, 0x10};
  uint8_t packet[OLED_CHUNK + 1U] = {0x40};
  car_oled_stage = 2U;
  if (Oled_Write(position, sizeof(position)) != HAL_OK)
  {
    return HAL_ERROR;
  }
  car_oled_stage = 3U;
  for (uint16_t offset = 0U; offset < OLED_WIDTH; offset += OLED_CHUNK)
  {
    for (uint16_t i = 0U; i < OLED_CHUNK; ++i)
    {
      packet[1U + i] = pixels[offset + i];
    }
    if (Oled_Write(packet, sizeof(packet)) != HAL_OK)
    {
      return HAL_ERROR;
    }
  }
  return HAL_OK;
}

static HAL_StatusTypeDef Oled_Line(uint8_t page, const char *text)
{
  uint8_t pixels[OLED_WIDTH] = {0};
  uint16_t column = 0U;
  while (*text != '\0' && column + 5U <= OLED_WIDTH)
  {
    if (*text >= 'A' && *text <= 'Z')
    {
      for (uint8_t i = 0; i < 5U; ++i)
      {
        pixels[column + i] = letters[*text - 'A'][i];
      }
    }
    else if (*text >= '0' && *text <= '9')
    {
      for (uint8_t i = 0; i < 5U; ++i) { pixels[column + i] = digits[*text - '0'][i]; }
    }
    else if (*text == '-')
    {
      for (uint8_t i = 0; i < 5U; ++i) { pixels[column + i] = 0x08U; }
    }
    column += 6U;
    ++text;
  }
  return Oled_WritePage(page, pixels);
}

static HAL_StatusTypeDef Oled_Mode(uint8_t mode)
{
  static const uint8_t labels[][MODE_GLYPH_COUNT] = {
    {0U, 1U, 4U, 5U}, {2U, 3U, 4U, 5U}, {6U, 7U}, {8U, 9U}, {10U, 11U}, {12U, 11U}
  };
  if (mode == CAR_STOP)
  {
    if (Oled_Line(2U, "STOP") != HAL_OK)
    {
      return HAL_ERROR;
    }
    return Oled_Line(3U, "");
  }

  uint8_t pixels[OLED_WIDTH] = {0};
  const uint8_t *label = labels[mode - CAR_STRAIGHT];
  const uint8_t glyph_count = mode >= CAR_PANEL_MODE_VARIABLE ? 2U : MODE_GLYPH_COUNT;
  for (uint8_t half = 0U; half < 2U; ++half)
  {
    for (uint8_t glyph = 0U; glyph < glyph_count; ++glyph)
    {
      for (uint8_t column = 0U; column < MODE_GLYPH_WIDTH; ++column)
      {
        pixels[glyph * MODE_GLYPH_WIDTH + column] = mode_glyphs[label[glyph]][half][column];
      }
    }
    if (Oled_WritePage(2U + half, pixels) != HAL_OK)
    {
      return HAL_ERROR;
    }
  }
  return HAL_OK;
}

static uint8_t KeyPressed(PanelKey *key, GPIO_PinState level, uint32_t now)
{
  if (level != key->sampled)
  {
    key->sampled = level;
    key->changed_at = now;
  }
  if (level != key->stable && now - key->changed_at >= KEY_DEBOUNCE_MS)
  {
    key->stable = level;
    return level == GPIO_PIN_RESET;
  }
  return 0U;
}

static void Oled_Init(void)
{
  /* 我按 SSD1306、128×64、I2C 配置屏幕。更换控制器或分辨率时，我先检查这里的命令喵 */
  uint8_t setup[] = {0x00,0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0x00,0x40,
                     0x8D,0x14,0x20,0x02,0xA1,0xC8,0xDA,0x12,0x81,0x7F,
                     0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0x2E};
  uint8_t display_on[] = {0x00, 0xAF};

  car_oled_address = 0U;
  car_oled_probe_3c = 0xFFU;
  car_oled_probe_3d = 0xFFU;
  car_oled_stage = 0U;
  car_oled_hal_status = 0U;
  car_oled_i2c_error = 0U;

  panel_i2c.Instance = I2C1;
  panel_i2c.Init.ClockSpeed = 100000U;
  panel_i2c.Init.DutyCycle = I2C_DUTYCYCLE_2;
  panel_i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  panel_i2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  panel_i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  panel_i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&panel_i2c) != HAL_OK)
  {
    car_oled_status = 1U;
    return;
  }

  car_oled_bus_levels = (uint8_t)((GPIOB->IDR >> 8) & 0x03U);
  if (car_oled_bus_levels != 0x03U)
  {
    car_oled_status = 2U;
    return;
  }
  for (uint16_t address = 0x3CU; address <= 0x3DU; ++address)
  {
    /* 我依次探测两个常见地址。传给 HAL 时左移一位，把最低位留给读写方向喵 */
    const HAL_StatusTypeDef probe = HAL_I2C_IsDeviceReady(
        &panel_i2c, (uint16_t)(address << 1), 1U, OLED_TIMEOUT_MS);
    if (address == 0x3CU)
    {
      car_oled_probe_3c = (uint8_t)probe;
    }
    else
    {
      car_oled_probe_3d = (uint8_t)probe;
    }
    if (probe == HAL_OK)
    {
      oled_address = (uint16_t)(address << 1);
      car_oled_address = (uint8_t)address;
      break;
    }
  }
  if (oled_address == 0U)
  {
    car_oled_status = 3U;
    return;
  }
  car_oled_stage = 1U;
  if (Oled_Write(setup, sizeof(setup)) != HAL_OK)
  {
    car_oled_status = 4U;
    oled_address = 0U;
    return;
  }
  for (uint8_t page = 0; page < OLED_PAGES; ++page)
  {
    if (Oled_Line(page, page == 2U ? "STOP" : "") != HAL_OK)
    {
      car_oled_status = 4U;
      oled_address = 0U;
      return;
    }
  }
  car_oled_stage = 4U;
  if (Oled_Write(display_on, sizeof(display_on)) != HAL_OK)
  {
    car_oled_status = 4U;
    oled_address = 0U;
    return;
  }
  shown_active = CAR_STOP;
  counts_shown = 0U;
  car_oled_status = 5U;
}

void CarPanel_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  /* 我把 PC6 接模式键、PC7 接停车键。引脚使用内部上拉，按键另一端接 GND 喵 */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  gpio.Pin = select_key.pin | GPIO_PIN_7 | overtake_key.pin | intercept_key.pin;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &gpio);
  /* 我用上电时的读数作为初始状态，避免已经按住的模式键触发起步喵 */
  select_key.sampled = select_key.stable = HAL_GPIO_ReadPin(GPIOC, select_key.pin);
  overtake_key.sampled = overtake_key.stable = HAL_GPIO_ReadPin(GPIOC, overtake_key.pin);
  intercept_key.sampled = intercept_key.stable = HAL_GPIO_ReadPin(GPIOC, intercept_key.pin);

  /* 我把 OLED 的 SCL 接 PB8、SDA 接 PB9。I2C 使用开漏输出，信号上拉到 3.3 V 喵 */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_I2C1_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  gpio.Mode = GPIO_MODE_AF_OD;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &gpio);
  oled_last_attempt_at = HAL_GetTick();
}

uint8_t CarPanel_ReadKeys(void)
{
  /* 我对模式键做消抖并取按下事件。停车键直接取低电平，按住期间优先停车喵 */
  const uint32_t now = HAL_GetTick();
  const GPIO_PinState select_level = HAL_GPIO_ReadPin(GPIOC, select_key.pin);
  const GPIO_PinState stop_level = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7);
  const uint8_t select = KeyPressed(&select_key, select_level, now);
  const uint8_t overtake = KeyPressed(&overtake_key, HAL_GPIO_ReadPin(GPIOC, overtake_key.pin), now);
  const uint8_t intercept = KeyPressed(&intercept_key, HAL_GPIO_ReadPin(GPIOC, intercept_key.pin), now);
  car_key_select_level = (uint8_t)select_level;
  car_key_start_level = (uint8_t)stop_level;
  return (select ? CAR_PANEL_SELECT : 0U) | (overtake ? CAR_PANEL_OVERTAKE : 0U) |
         (intercept ? CAR_PANEL_INTERCEPT : 0U) |
         (stop_level == GPIO_PIN_RESET ? CAR_PANEL_STOP : 0U);
}

void CarPanel_Show(uint8_t active)
{
  if (oled_address == 0U)
  {
    /* 我只在停车时重试初始化，因为清屏要写八页，可能耽误行驶控制喵 */
    if (active == CAR_STOP && HAL_GetTick() - oled_last_attempt_at >= oled_retry_delay)
    {
      __HAL_RCC_I2C1_FORCE_RESET();
      __HAL_RCC_I2C1_RELEASE_RESET();
      Oled_Init();
      oled_last_attempt_at = HAL_GetTick();
      oled_retry_delay = OLED_RETRY_MS;
    }
    return;
  }
  /* 我只在档位变化时刷新屏幕，保持同一档位时跳过 I2C 写入喵 */
  if (active > CAR_PANEL_MODE_INTERCEPT || active == shown_active)
  {
    return;
  }
  if (Oled_Mode(active) != HAL_OK)
  {
    car_oled_status = 4U;
    oled_address = 0U;
    oled_last_attempt_at = HAL_GetTick();
    return;
  }
  shown_active = active;
}

static void ThreeDigits(char *p, uint32_t value)
{
  if (value > 999U) { value = 999U; }
  p[0] = (char)('0' + value / 100U);
  p[1] = (char)('0' + value / 10U % 10U);
  p[2] = (char)('0' + value % 10U);
}

void CarPanel_ShowCounts(int32_t left, int32_t right, int32_t distance_mm, uint32_t now)
{
  if (!oled_address || now - last_counts_at < 100U) { return; }
  last_counts_at = now;
  const int32_t counts[3] = {left, right, distance_mm};
  static const uint8_t pages[3] = {6U, 7U, 4U};
  static const char labels[3] = {'L', 'R', 'D'};
  const uint8_t side = counts_side;
  const uint8_t bit = (uint8_t)(1U << side);
  counts_side = (uint8_t)((side + 1U) % 3U);
  /* 轮流更新左右计数和毫米里程，每次最多写一行，同一数值不重复发送喵 */
  if ((counts_shown & bit) && shown_counts[side] == counts[side]) { return; }

  char text[17];
  char reversed[10];
  uint8_t end = 0U, digits_used = 0U;
  text[end++] = labels[side];
  text[end++] = ' ';
  uint32_t magnitude = (uint32_t)counts[side];
  if (counts[side] < 0) {
    text[end++] = '-';
    /* 无符号减法允许显示最小的有符号 32 位值，不会发生溢出喵 */
    magnitude = 0U - magnitude;
  }
  do {
    reversed[digits_used++] = (char)('0' + magnitude % 10U);
    magnitude /= 10U;
  } while (magnitude != 0U);
  while (digits_used != 0U) { text[end++] = reversed[--digits_used]; }
  if (side == 2U) {
    text[end++] = ' ';
    text[end++] = 'M';
    text[end++] = 'M';
  }
  text[end] = '\0';

  if (Oled_Line(pages[side], text) != HAL_OK) {
    car_oled_status = 4U;
    oled_address = 0U;
    oled_last_attempt_at = now;
    return;
  }
  shown_counts[side] = counts[side];
  counts_shown |= bit;
}

void CarPanel_ShowRace(uint32_t elapsed, int32_t speed, uint8_t state, uint8_t fault, uint32_t now)
{
  /* 低频刷新计时和轮速，避免每轮调度都阻塞等待 OLED 传输喵 */
  if (!oled_address || now - last_telemetry_at < 500U) { return; }
  last_telemetry_at = now;
  char text[] = "T000S V000CMS R0 E00";
  ThreeDigits(&text[1], elapsed / 1000U);
  ThreeDigits(&text[7], speed > 0 ? (uint32_t)speed / 10U : 0U);
  text[15] = (char)('0' + state);
  text[18] = (char)('0' + fault / 10U);
  text[19] = (char)('0' + fault % 10U);
  if (Oled_Line(5U, text) != HAL_OK) {
    car_oled_status = 4U;
    oled_address = 0U;
    oled_last_attempt_at = now;
  }
}

void CarPanel_ClearRace(void)
{
  if (oled_address && Oled_Line(5U, "") != HAL_OK) {
    car_oled_status = 4U;
    oled_address = 0U;
    oled_last_attempt_at = HAL_GetTick();
  }
}
