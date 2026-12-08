#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H
/* Wiring: CAN1 = H7 FDCAN3 + DM yaw/pitch + C610 feeder.
 *         CAN2 = right C620 ID1 (0x201), left C620 ID3 (0x203).
 * IDs below are ESC numbers, not feedback arbitration IDs. */
#define CONTROL_LEFT_SWITCH  1
#define CONTROL_RIGHT_SWITCH 0
/* Commissioned CAN1 motors use 0x30/0x31 and return those full bytes in
 * nominal feedback. Keep this explicit legacy profile; do not accept arbitrary
 * nonstandard status values. 0x8..0xF are never accepted by this profile. */
#ifndef CONTROL_DM_HEADER_ID_COMPAT
#define CONTROL_DM_HEADER_ID_COMPAT 1
#endif
/* Automatic arbitration retry is bounded by this pending-mailbox lifetime. */
#define CONTROL_CAN1_TX_MAX_AGE_MS 2U
#define CONTROL_INPUT_TIMEOUT_MS 100U
#define CONTROL_ARM_NEUTRAL_MS   200U
#define CONTROL_SOURCE_HOLD_MS   1000U
#define CONTROL_IMU_TIMEOUT_MS   20U
#define CONTROL_HOME_TIMEOUT_MS  20000U
/* Physical vehicle front, operator aligned and read on 2026-09-20. */
#define CONTROL_YAW_ZERO_RAD     (-2.24793744f)
#define CONTROL_YAW_RELATIVE_SIGN 1.0f
#define CONTROL_MOUSE_YAW_SCALE  3.0f
#define CONTROL_MOUSE_PITCH_SCALE (-3.0f)
/* Keep the gimbal control loop independent from the chassis command link.
 * Set to 1 when this board is also responsible for driving the chassis. */
#ifndef CONTROL_SEND_CHASSIS_COMMANDS
#define CONTROL_SEND_CHASSIS_COMMANDS 0
#endif
/* USART1 PB7 RX: standard DJI/SRP referee framing + 0x0304 keyboard input.
 * Standard A5 frames are NOT the A9 53 / 921600 video-controller protocol. */
/* 0: keyboard/mouse carried by existing DR16; 1: USART1 A5/0304.
 * The shortcut changes stick versus keyboard operation, not UART baud. */
#ifndef CONTROL_KEYBOARD_UART1
#define CONTROL_KEYBOARD_UART1   0
#endif
#define CONTROL_HEAT_DIRECT     0
#define CONTROL_HEAT_H7_PROXY   1
#define CONTROL_HEAT_BENCH      2
/* H7 sends 0x500 but has no referee freshness flag. See release notes. */
#define CONTROL_HEAT_POLICY     CONTROL_HEAT_H7_PROXY
/* Allow firing on a bench when H7/referee heat frames are not connected.
 * A fresh H7 0x500 or referee heat frame still overrides these defaults. */
#ifndef CONTROL_HEAT_ALLOW_MISSING
#define CONTROL_HEAT_ALLOW_MISSING 1
#endif
#define CONTROL_HEAT_TIMEOUT_MS 500U
#define CONTROL_HEAT_MARGIN     20.0f
#define CONTROL_HEAT_PER_SHOT   10.0f
/* CAN1 logs consistently show the feeder feedback at 0x204. */
#define CONTROL_FEEDER_ESC_ID    4
#define CONTROL_FRIC_RIGHT_ID   1
#define CONTROL_FRIC_LEFT_ID    3
/* Set measured pockets before feeding; zero keeps friction testing available. */
#ifndef CONTROL_FEEDER_POCKETS
#define CONTROL_FEEDER_POCKETS  0U
#endif
#define CONTROL_FEEDER_GEAR     36.0f
#define CONTROL_FEEDER_DIRECTION 1.0f
#define CONTROL_FEEDER_RATE     400.0f /* motor rotor rad/s, original working value */
#define CONTROL_FEEDER_MAX_CURRENT 10000.0f /* C610 */
#define CONTROL_SHOT_INTERVAL_MS 120U
#define CONTROL_SHOT_TIMEOUT_MS 1500U
#define CONTROL_FRIC_RAMP       1000.0f /* rotor rad/s per second */
#define CONTROL_FRIC_READY_MS   200U
#define CONTROL_FRIC_TOLERANCE  40.0f
#endif
