#include "main.h"
#include "race_io.h"
#include "race_config.h"

#define FRAME_SIZE 18U
#define FRAME_DATA_SIZE 16U
#define FRAME_VERSION 4U
#define RX_SIZE 64U

static UART_HandleTypeDef radio;
static uint8_t tx[FRAME_SIZE];
static volatile uint8_t rx[RX_SIZE], rx_head, rx_tail, rx_fault;
static uint8_t frame[FRAME_SIZE], frame_used, radio_ok, peer_seen;
static RacePeer peer;
volatile uint32_t race_rx_frames;
volatile uint32_t race_rx_errors;
volatile uint8_t race_radio_ready;
volatile uint32_t race_link_test_sent, race_link_test_received;

#if RACE_ENABLE_HCSR04
static volatile uint32_t echo_start, echo_width, echo_stamp;
static volatile uint8_t echo_state;
static uint32_t trigger_at;
static uint16_t range_mm[2];
static uint32_t range_at[2];
static volatile uint8_t sensor;
#endif

/* 无线串口只负责透明传输。CRC、角色、任务、会话和新鲜度由应用层检查喵 */
static uint16_t FrameCrc(const uint8_t *data, uint8_t length)
{
  uint16_t crc = 0xFFFFU;
  for (uint8_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8U; ++bit) {
      crc = (uint16_t)((crc & 1U) ? (crc >> 1) ^ 0xA001U : crc >> 1);
    }
  }
  return crc;
}

static uint16_t Word(const uint8_t *p)
{
  return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

void RaceIO_Init(void)
{
  GPIO_InitTypeDef pin = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();
  /* 两个提示模块均为低电平触发，配置输出前先预置高电平以避免上电误响喵 */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_SET);
  pin.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  pin.Mode = GPIO_MODE_OUTPUT_PP;
  HAL_GPIO_Init(GPIOD, &pin);
  pin.Pin = GPIO_PIN_9 | GPIO_PIN_10;
  pin.Mode = GPIO_MODE_AF_PP;
  pin.Pull = GPIO_PULLUP;
  pin.Alternate = GPIO_AF7_USART1;
  HAL_GPIO_Init(GPIOA, &pin);

  radio.Instance = USART1;
  radio.Init.BaudRate = RACE_UART_BAUD;
  radio.Init.WordLength = UART_WORDLENGTH_8B;
  radio.Init.StopBits = UART_STOPBITS_1;
  radio.Init.Parity = UART_PARITY_NONE;
  radio.Init.Mode = UART_MODE_TX_RX;
  radio.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  radio.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&radio) == HAL_OK) {
    radio_ok = 1U;
    race_radio_ready = 1U;
    HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    __HAL_UART_ENABLE_IT(&radio, UART_IT_RXNE);
  }

#if RACE_ENABLE_HCSR04
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM5_CLK_ENABLE();
  /* 本工程 APB1 定时器时钟为 16 MHz，TIM5 每微秒加一；改时钟时需要重算 PSC 喵 */
  TIM5->PSC = 15U;
  TIM5->ARR = 0xFFFFFFFFU;
  TIM5->EGR = TIM_EGR_UG;
  TIM5->CR1 = TIM_CR1_CEN;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
  pin.Pin = GPIO_PIN_13;
  pin.Mode = GPIO_MODE_OUTPUT_PP;
  pin.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &pin);
  pin.Pin = GPIO_PIN_14;
  pin.Mode = GPIO_MODE_IT_RISING_FALLING;
  pin.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &pin);
  pin.Pin = GPIO_PIN_15;
  HAL_GPIO_Init(GPIOD, &pin);
  pin.Pin = GPIO_PIN_2;
  pin.Mode = GPIO_MODE_OUTPUT_PP;
  pin.Pull = GPIO_NOPULL;
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET);
  HAL_GPIO_Init(GPIOD, &pin);
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5U, 0U);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
#endif
}

void USART1_IRQHandler(void)
{
  const uint32_t sr = USART1->SR;
  if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0U) {
    const uint8_t byte = (uint8_t)USART1->DR;
    const uint8_t next = (rx_head + 1U) & (RX_SIZE - 1U);
    if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) || next == rx_tail) {
      rx_fault = 1U;
    } else {
      rx[rx_head] = byte;
      rx_head = next;
    }
  }
  /* 接收只入环形缓冲，发送交给 HAL 中断，主循环不用等一帧发完喵 */
  HAL_UART_IRQHandler(&radio);
  /* HAL 若因串口错误关闭接收中断，恢复环形缓冲的接收入口喵 */
  __HAL_UART_ENABLE_IT(&radio, UART_IT_RXNE);
}

#if RACE_ENABLE_HCSR04
void EXTI15_10_IRQHandler(void)
{
  const uint16_t pending = EXTI->PR & (GPIO_PIN_14 | GPIO_PIN_15);
  __HAL_GPIO_EXTI_CLEAR_IT(pending);
  const uint16_t echo = sensor ? GPIO_PIN_15 : GPIO_PIN_14;
  GPIO_TypeDef *port = sensor ? GPIOD : GPIOB;
  if (!(pending & echo)) { return; }
  if (HAL_GPIO_ReadPin(port, echo) == GPIO_PIN_SET && echo_state == 1U) {
    echo_start = TIM5->CNT;
    echo_state = 2U;
  } else if (HAL_GPIO_ReadPin(port, echo) == GPIO_PIN_RESET && echo_state == 2U) {
    echo_width = TIM5->CNT - echo_start;
    echo_stamp = HAL_GetTick();
    echo_state = 3U;
  }
}
#endif

void RaceIO_Poll(uint32_t now)
{
  if (rx_fault) {
    rx_fault = 0U;
    frame_used = 0U;
    ++race_rx_errors;
  }
  while (rx_tail != rx_head) {
    const uint8_t byte = rx[rx_tail];
    rx_tail = (rx_tail + 1U) & (RX_SIZE - 1U);
    if (frame_used == 0U && byte != 0xA7U) { continue; }
    frame[frame_used++] = byte;
    if (frame_used == FRAME_SIZE) {
      frame_used = 0U;
      if (frame[1] != FRAME_VERSION || FrameCrc(frame, FRAME_DATA_SIZE) != Word(&frame[FRAME_DATA_SIZE])) {
        ++race_rx_errors;
        continue;
      }
      if (peer_seen && now - peer.received_at <= RACE_LINK_TIMEOUT_MS &&
          frame[2] == peer.role && Word(&frame[8]) == peer.session &&
          ((uint8_t)(frame[7] - peer.sequence) == 0U ||
           (uint8_t)(frame[7] - peer.sequence) > 127U)) { continue; }
      peer = (RacePeer){frame[2], frame[3], frame[4], frame[5], frame[6], frame[7],
                        Word(&frame[8]), Word(&frame[10]), now,
                        (uint32_t)Word(&frame[12]) | ((uint32_t)Word(&frame[14]) << 16)};
      peer_seen = 1U;
      ++race_rx_frames;
    }
  }

#if RACE_ENABLE_HCSR04
  if (echo_state == 3U) {
    const uint32_t width = echo_width;
    const uint32_t stamp = echo_stamp;
    uint16_t sample_mm = width >= 115U && width <= 23500U ? (uint16_t)(width * 343U / 2000U) : 0U;
#if RACE_HCSR04_LONG_ECHO_CLEAR
    if (width >= 33000U && width <= 42000U) { sample_mm = 4000U; }
#endif
    /* 无效脉冲不覆盖最近有效距离，也不延长其有效期；连续丢回波仍会超时停车喵 */
    if (sample_mm != 0U) {
      range_mm[sensor] = sample_mm;
      range_at[sensor] = stamp;
    }
    echo_state = 0U;
  }
  if (now - trigger_at >= 70U) {
    trigger_at = now;
    echo_state = 0U;
    sensor ^= 1U;
    GPIO_TypeDef *port = sensor ? GPIOD : GPIOB;
    const uint16_t trigger = sensor ? GPIO_PIN_2 : GPIO_PIN_13;
    echo_state = 1U;
    HAL_GPIO_WritePin(port, trigger, GPIO_PIN_SET);
    const uint32_t start = TIM5->CNT;
    while (TIM5->CNT - start < 12U) { }
    HAL_GPIO_WritePin(port, trigger, GPIO_PIN_RESET);
  }
#endif
}

uint8_t RaceIO_Send(const RacePeer *sample)
{
  if (!radio_ok || radio.gState != HAL_UART_STATE_READY) { return 0U; }
  tx[0] = 0xA7U; tx[1] = FRAME_VERSION; tx[2] = sample->role; tx[3] = sample->mission;
  tx[4] = sample->state; tx[5] = sample->lap; tx[6] = sample->merge_bits;
  tx[7] = sample->sequence;
  tx[8] = (uint8_t)sample->session; tx[9] = (uint8_t)(sample->session >> 8);
  tx[10] = (uint8_t)sample->speed_mm_s; tx[11] = (uint8_t)(sample->speed_mm_s >> 8);
  /* 里程按小端拆成四字节，和前面的状态字段一同校验，两车必须同时更新喵 */
  for (uint8_t i = 0U; i < 4U; ++i) { tx[12U + i] = (uint8_t)(sample->distance_mm >> (8U * i)); }
  const uint16_t crc = FrameCrc(tx, FRAME_DATA_SIZE);
  tx[16] = (uint8_t)crc; tx[17] = (uint8_t)(crc >> 8);
  return HAL_UART_Transmit_IT(&radio, tx, sizeof(tx)) == HAL_OK;
}

void RaceIO_BenchLink(uint8_t role, uint32_t now)
{
  static uint32_t sent_at, seen_frames;
  static uint8_t sequence, waiting;
  RacePeer sample = {0};
  /* 使用试车任务号，正式比赛状态机不会把这些帧当作启动指令喵 */
  const uint16_t test_session = 0xB030U;
  if (seen_frames != race_rx_frames && RaceIO_Peer(&sample, now)) {
    if (sample.mission == 0U && sample.session == test_session) {
      if (role == 1U && sample.role == 0U && sample.state == 1U) {
        sample.role = 1U;
        sample.state = 2U;
        if (!RaceIO_Send(&sample)) { return; }
        ++race_link_test_received;
        ++race_link_test_sent;
      } else if (role == 0U && sample.role == 1U && sample.state == 2U &&
                 waiting && sample.sequence == sequence) {
        waiting = 0U;
        ++race_link_test_received;
      }
    }
    seen_frames = race_rx_frames;
  }
  /* 只让领车定期发起测试，追车响应后保持空闲，避免两端同时占用信道喵 */
  if (role == 0U && now - sent_at >= 250U) {
    sample = (RacePeer){0U, 0U, 1U, 0U, 0U, (uint8_t)(sequence + 1U), test_session, 0U, 0U, 0U};
    if (RaceIO_Send(&sample)) {
      sent_at = now;
      sequence = sample.sequence;
      waiting = 1U;
      ++race_link_test_sent;
    }
  }
}

uint8_t RaceIO_Peer(RacePeer *sample, uint32_t now)
{
  if (!peer_seen || now - peer.received_at > RACE_LINK_TIMEOUT_MS) { return 0U; }
  *sample = peer;
  return 1U;
}

uint16_t RaceIO_Range(uint32_t now)
{
#if RACE_ENABLE_HCSR04
  uint16_t nearest = 0U;
  for (uint8_t i = 0; i < 2U; ++i) {
    if (now - range_at[i] <= RACE_RANGE_TIMEOUT_MS && range_mm[i] &&
        (!nearest || range_mm[i] < nearest)) { nearest = range_mm[i]; }
  }
  return nearest;
#else
  (void)now;
  return 0U;
#endif
}

void RaceIO_Signal(uint8_t enabled)
{
  RaceIO_SetIndicators(enabled, enabled);
}

void RaceIO_SetIndicators(uint8_t light, uint8_t buzzer)
{
  /* LED 可以单独常亮，两个输出均保持低电平触发喵 */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, light ? GPIO_PIN_RESET : GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, buzzer ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
