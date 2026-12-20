#ifndef CAR_PROFILE_H
#define CAR_PROFILE_H

/* 本车独有的标定值集中在这里；更换电机、接线或底盘后只改本车工程喵 */
#define CAR_PROFILE_ROLE 0U
#define CAR_PROFILE_LEFT_IN1 GPIO_PIN_SET
#define CAR_PROFILE_RIGHT_IN1 GPIO_PIN_RESET
#define CAR_PROFILE_LEFT_SIGN (-1)
#define CAR_PROFILE_RIGHT_SIGN 1
#define CAR_PROFILE_STRAIGHT_TRIM (-1)
/* CPR 填轮胎转一圈的实际编码计数，周长单位为毫米；未标定时保持 0 喵 */
/* 车一实测左 1057.2、右 1068.4 计数每圈，滚动周长 154.4 mm，按固件的整数参数取整喵 */
#define CAR_PROFILE_LEFT_CPR 1057U
#define CAR_PROFILE_RIGHT_CPR 1068U
#define CAR_PROFILE_LEFT_CIRC_MM 154U
#define CAR_PROFILE_RIGHT_CIRC_MM 154U

#endif
