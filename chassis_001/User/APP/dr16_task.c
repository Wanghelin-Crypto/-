#include "dr16_task.h"
#include "cmsis_os.h"
#include "user_lib.h"
#include "arm_math.h"
#include "Referee.h"
#include "can_bsp.h"
#include "bsp_buzzer.h"
#include "debug_task.h"
#include "external_imu_uart.h"
extern INS_t INS;
#include <string.h>
#include <math.h>

/* DBUS stays available for diagnostics. The receiver is on the gimbal;
 * only fresh gimbal CAN commands are allowed to control this chassis. */
uint8_t rx_buff[BUFF_SIZE * 2];
uint8_t Referee_buf[400];
extern chassis_t chassis_move;
extern vmc_leg_t right, left;
extern float speed_K, leg_target;
extern uint8_t step_flag, LegL_Swing_start_flag;
extern uint16_t step_time;
extern float LegR_Swing_flag, LegL_Swing_flag;
extern uint8_t LegR_Swing_slope_flag, LegL_Swing_slope_flag;
DR16_t DR16;
Host_Ctrl_t host_ctrl;
Gimbal_t gimbal_ctrl;

uint8_t chassis_func[2];
uint8_t mount_step_flag, cushioning_flag;
uint8_t mount_step_flag_last, cushioning_flag_last;
uint8_t mount_step, cushioning, chassis_function;
int16_t jump_sw, jump_sw_last;
int16_t Can_rx_debugdata[4];
uint8_t Can_rx_func[8];
float RelativeAngle, target_v_x;
float chassis_motion_heading;
volatile uint8_t chassis_control_mode;
volatile uint8_t chassis_motion_active;
volatile chassis_command_diag_t chassis_command_diag;

#define COMMAND_TIMEOUT_MS 100U
static volatile uint32_t mode_rx_ms, motion_rx_ms;
static volatile uint8_t mode_seen, motion_seen, mode_flags;
static uint8_t stop_seen, enable_requested, was_running;
static uint8_t joint_unready_latched;
static int8_t vector_drive_sign = 1;
static uint8_t vector_mode;

static int16_t read_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void receive_start(UART_HandleTypeDef *uart, uint8_t *buf, uint16_t size)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(uart, buf, size) == HAL_OK) {
        /* A half-buffer event is not a complete DBUS/referee packet. */
        __HAL_DMA_DISABLE_IT(uart->hdmarx, DMA_IT_HT);
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart->Instance == USART10) {
        if (size <= sizeof(Referee_buf)) Referee_UART_RxCbHandler(Referee_buf, size);
        receive_start(uart, Referee_buf, sizeof(Referee_buf));
    } else if (uart->Instance == UART5) {
        if (size == BUFF_SIZE || size == sizeof(rx_buff)) {
            const uint8_t *p = rx_buff + size - BUFF_SIZE;
            DR16.CH1 = (int16_t)((p[0] | p[1] << 8) & 0x07ff) - 1024;
            DR16.CH2 = (int16_t)((p[1] >> 3 | p[2] << 5) & 0x07ff) - 1024;
            DR16.CH3 = (int16_t)((p[2] >> 6 | p[3] << 2 | p[4] << 10) & 0x07ff) - 1024;
            DR16.CH4 = (int16_t)((p[4] >> 1 | p[5] << 7) & 0x07ff) - 1024;
            DR16.SW1 = (p[5] >> 6) & 3U;
            DR16.SW2 = (p[5] >> 4) & 3U;
        }
        receive_start(uart, rx_buff, sizeof(rx_buff));
    } else if (uart->Instance == UART7) {
        ExternalIMU_UART_RxEventCallback(uart, size);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == UART5) {
        memset(&DR16, 0, sizeof(DR16));
        receive_start(uart, rx_buff, sizeof(rx_buff));
    } else if (uart->Instance == USART10) {
        receive_start(uart, Referee_buf, sizeof(Referee_buf));
    } else if (uart->Instance == UART7) {
        ExternalIMU_UART_ErrorCallback(uart);
    }
}

void host_ctrl_modefbdata(Host_Ctrl_t *host, uint8_t *data, uint32_t len)
{
    if (len == FDCAN_DLC_BYTES_8) host->mode = data[0];
}

void host_ctrl_speedfbdata(Host_Ctrl_t *host, uint8_t *data, uint32_t len)
{
    if (len != FDCAN_DLC_BYTES_8) return;
    host->Speed_X = read_i16(data);
    host->Speed_Y = read_i16(data + 2);
    host->Speed_Z = read_i16(data + 4);
    host->RelativeAngle = read_i16(data + 6);
}

void Host_Ctrl_RxCallback(uint32_t id, uint8_t *data, uint32_t len)
{
    /* Other CAN3 traffic, including the supercapacitor, cannot refresh these
     * two independent command deadlines. Invalid command frames stop control. */
    if (id == 0x400UL) {
        if (len != FDCAN_DLC_BYTES_8 ||
            (data[1] != 0U && data[1] != 3U && data[1] != 4U)) {
            mode_seen = 0;
            return;
        }
        mode_flags = data[0];
        for (uint8_t i = 0; i < 8; i++) Can_rx_func[i] = (data[0] >> i) & 1U;
        host_ctrl.mode = data[1];
        for (uint8_t i = 0; i < 3; i++) Can_rx_debugdata[i] = read_i16(data + 2 + 2 * i);
        mode_rx_ms = HAL_GetTick();
        mode_seen = 1;
    } else if (id == 0x401UL) {
        Host_Ctrl_t motion = {0};
        if (len != FDCAN_DLC_BYTES_8) { motion_seen = 0; return; }
        host_ctrl_speedfbdata(&motion, data, len);
        if (motion.Speed_X < -1000 || motion.Speed_X > 1000 ||
            motion.Speed_Y < -1000 || motion.Speed_Y > 1000 ||
            motion.Speed_Z < -660 || motion.Speed_Z > 660 ||
            motion.RelativeAngle < -3142 || motion.RelativeAngle > 3142) {
            motion_seen = 0;
            return;
        }
        host_ctrl.Speed_X = motion.Speed_X;
        host_ctrl.Speed_Y = motion.Speed_Y;
        /* Signed height rate, -660..660. The paired gimbal maps right-UP
         * plus right-stick Y here, with translation zeroed in this same frame. */
        host_ctrl.Speed_Z = motion.Speed_Z;
        host_ctrl.RelativeAngle = motion.RelativeAngle;
        motion_rx_ms = HAL_GetTick();
        motion_seen = 1;
    } else if (id == 0x402UL && len == FDCAN_DLC_BYTES_8) {
        gimbal_ctrl.Booster_Speed_L = read_i16(data);
        gimbal_ctrl.Booster_Speed_R = read_i16(data + 2);
        gimbal_ctrl.pitch = read_i16(data + 4);
        Can_rx_debugdata[3] = read_i16(data + 6);
    }
}

static void command_stop(chassis_stop_reason_t reason)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (enable_requested || was_running || chassis_move.start_flag) {
        ++chassis_command_diag.stops;
        chassis_command_diag.last_stop_ms = HAL_GetTick();
        chassis_command_diag.last_stop_reason = (uint8_t)reason;
        chassis_command_diag.last_stop_recovery = chassis_move.recover_flag;
        chassis_command_diag.last_stop_mode = chassis_control_mode;
    }
    uint8_t cancel_start_beep = chassis_move.start_time_flag;
    chassis_control_mode = 0;
    chassis_motion_active = 0;
    chassis_motion_heading = 0.0f;
    vector_drive_sign = 1;
    vector_mode = 0;
    chassis_move.start_flag = 0;
    chassis_move.start_time_flag = 0;
    chassis_move.start_time = 0;
    chassis_move.recover_flag = 0;
    step_flag = 0; step_time = 0;
    LegL_Swing_start_flag = 0;
    LegR_Swing_flag = LegL_Swing_flag = 0;
    LegR_Swing_slope_flag = LegL_Swing_slope_flag = 0;
    chassis_move.jump_flag = 0;
    chassis_move.jump_status_l = chassis_move.jump_status_r = 0;
    chassis_move.jump_time_l = chassis_move.jump_time_r = 0;
    chassis_move.spin_flag = 0;
    chassis_move.target_v = chassis_move.v_set = target_v_x = 0.0f;
    chassis_move.turn_T = 0.0f;
    chassis_move.x_set = chassis_move.x_filter = 0.0f;
    chassis_move.turn_set = chassis_move.total_yaw;
    chassis_move.leg_set = leg_target = Leg_length;
    chassis_move.leg_left_set = chassis_move.leg_right_set = Leg_length;
    cushioning_flag = mount_step_flag = jump_sw = 0;
    gimbal_ctrl.gimbal_state = gimbal_ctrl.booster_state = 0;
    enable_requested = was_running = 0;
    __set_PRIMASK(irq);
    if (cancel_start_beep) BSP_Buzzer_Set(0);
}

void Chassis_Control_Stop(chassis_stop_reason_t reason)
{
    stop_seen = 0;
    command_stop(reason);
}

/* Motor feedback state 1 means enabled. Disabled or faulted joints must not
 * leave the remaining motors balancing alone. Keep the first rejection until
 * an explicit disabled command; feedback returning alone cannot rearm. */
static uint8_t command_joint_unready_mask(uint32_t now)
{
    uint8_t mask = 0, states[4];
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0; i < 4; ++i) {
        states[i] = chassis_move.joint_motor[i].para.state;
        if (states[i] != 1u) mask |= (uint8_t)(1u << i);
    }
    if (mask && !joint_unready_latched) {
        chassis_command_diag.last_joint_unready_ms = now;
        chassis_command_diag.last_joint_unready_mask = mask;
        for (uint8_t i = 0; i < 4; ++i)
            chassis_command_diag.last_joint_unready_states[i] = states[i];
        joint_unready_latched = 1;
    }
    __set_PRIMASK(irq);
    return mask;
}

/* Called every 10 ms, also exercised directly by the command regression test. */
void Chassis_Command_Update(void)
{
    Host_Ctrl_t command;
    uint32_t irq = __get_PRIMASK();
    uint32_t now, mode_time, motion_time;
    uint8_t seen_mode, seen_motion, flags;
    __disable_irq();
    command = host_ctrl;
    mode_time = mode_rx_ms; motion_time = motion_rx_ms;
    seen_mode = mode_seen; seen_motion = motion_seen; flags = mode_flags;
    now = HAL_GetTick();
    __set_PRIMASK(irq);

    if (!seen_mode || !seen_motion || (uint32_t)(now - mode_time) > COMMAND_TIMEOUT_MS ||
        (uint32_t)(now - motion_time) > COMMAND_TIMEOUT_MS) {
        stop_seen = 0;
        command_stop(CHASSIS_STOP_COMMAND_TIMEOUT);
        return;
    }
    /* Explicit disabled frames rearm after link loss or a fall. Returning
     * CAN traffic alone must not restart a chassis that has already stopped. */
    if (command.mode == 0U) {
        stop_seen = 1;
        joint_unready_latched = 0;
        command_stop(CHASSIS_STOP_REMOTE_DISABLED);
        return;
    }
#if EXTERNAL_IMU_ENABLED
    if (!INS.ins_flag || !ExternalIMU_UART_IsHealthy()) {
        stop_seen = 0;
        command_stop(CHASSIS_STOP_NOT_READY);
        return;
    }
#endif
    if (command_joint_unready_mask(now)) {
        stop_seen = 0;
        command_stop(CHASSIS_STOP_JOINT_NOT_READY);
        return;
    }
    if (!(flags & 8U) || !stop_seen || (was_running && !chassis_move.start_flag)) {
        chassis_stop_reason_t reason = !(flags & 8U) ? CHASSIS_STOP_NOT_READY :
            ((was_running && !chassis_move.start_flag) ? CHASSIS_STOP_FALL : CHASSIS_STOP_REARM_REQUIRED);
        stop_seen = 0;
        command_stop(reason);
        return;
    }

    /* Gimbal sends an already calibrated angle: zero means vehicle forward.
     * No old encoder offset or 90-degree phase shift belongs in this mapping. */
    RelativeAngle = command.RelativeAngle / 1000.0f;
    if (RelativeAngle > pi) RelativeAngle -= 2.0f * pi;
    if (RelativeAngle < -pi) RelativeAngle += 2.0f * pi;

    if (!enable_requested) {
        enable_requested = 1;
        ++chassis_command_diag.enable_requests;
        chassis_move.start_time_flag = 1;
        chassis_move.start_time = 80; /* Existing 80 x 10 ms startup delay. */
        chassis_motion_active = 0;
        chassis_move.x_set = chassis_move.x_filter = 0.0f;
        BSP_Buzzer_Set(400);
        return;
    }
    if (chassis_move.start_time_flag && chassis_move.start_time > 0) {
        chassis_move.start_time--;
        if (chassis_move.start_time == 0) {
            float pitch, theta_r, theta_l;
            uint8_t recovery = 0;
            irq = __get_PRIMASK();
            __disable_irq();
            pitch = chassis_move.myPithR;
            theta_r = right.theta; theta_l = left.theta;
            __set_PRIMASK(irq);
            /* Classify equivalent angles locally; never rewrite VMC state. */
            pitch = angle_wrap(pitch, 2.0f*pi);
            theta_r = angle_wrap(theta_r, 2.0f*pi);
            theta_l = angle_wrap(theta_l, 2.0f*pi);
            if (!isfinite(pitch) || !isfinite(theta_r) || !isfinite(theta_l)) {
                stop_seen = 0;
                command_stop(CHASSIS_STOP_INVALID_POSE);
                return;
            }
            if (fabsf(pitch) > 1.0f) recovery = 2;
            else if (fabsf(theta_r) > 0.6f || fabsf(theta_l) > 0.6f) recovery = 1;
            /* A leg task must not see recover=1 while start is still zero and
             * clear the new recovery state. Publish the completed state once. */
            irq = __get_PRIMASK();
            __disable_irq();
            chassis_move.x_set = chassis_move.x_filter = 0.0f;
            chassis_move.recover_flag = recovery;
            chassis_move.start_time_flag = 0;
            chassis_control_mode = command.mode;
            was_running = 1;
            chassis_move.start_flag = 1;
            ++chassis_command_diag.starts;
            __set_PRIMASK(irq);
            BSP_Buzzer_Set(0);
        }
    }
    if (!chassis_move.start_flag) return;

    was_running = 1;
    chassis_control_mode = command.mode;
    gimbal_ctrl.gimbal_state = 1;
    gimbal_ctrl.booster_state = (flags >> 4) & 1U;
    cushioning_flag = flags & 1U;
    mount_step_flag = (flags >> 1) & 1U;
    /* Right-UP selects height adjustment on the gimbal. It never jumps. */
    jump_sw = 0;

    int16_t motion_y = (command.Speed_Y > CHASSIS_MOTION_DEADBAND ||
                        command.Speed_Y < -CHASSIS_MOTION_DEADBAND) ? command.Speed_Y : 0;
    int16_t motion_x = (command.Speed_X > CHASSIS_MOTION_DEADBAND ||
                        command.Speed_X < -CHASSIS_MOTION_DEADBAND) ? command.Speed_X : 0;
    uint8_t moving = motion_x != 0 || motion_y != 0;
    float target_y = motion_y / 1000.0f * speed_K;
    float target_x = motion_x / 1000.0f * speed_K;
    /* Bound diagonals to the existing maximum translational speed. */
    float magnitude = sqrtf(target_x*target_x + target_y*target_y);
    if (magnitude > speed_K && magnitude > 0.0f) {
        target_y *= speed_K / magnitude;
        target_x *= speed_K / magnitude;
    }
    float forward = target_y * arm_cos_f32(RelativeAngle)
                  + target_x * arm_sin_f32(RelativeAngle);
    /* Latch forward/reverse when starting a stick gesture. Do not flip the
     * heading by 180 degrees when Y jitters across zero during lateral travel.
     * Releasing the stick or changing chassis mode selects a new direction. */
    if (moving && (!chassis_motion_active || vector_mode != command.mode))
        vector_drive_sign = motion_y < 0 ? -1 : 1;
    vector_mode = command.mode;
    /* Positive RC X is gimbal-right; positive yaw is counter-clockwise. */
    float heading = RelativeAngle;
    if (moving) {
        /* Heading remains well-defined even when the speed allowance is zero. */
        float offset = atan2f(-(float)motion_x * vector_drive_sign,
                               (float)motion_y * vector_drive_sign);
        heading = angle_wrap(RelativeAngle + offset, 2.0f*pi);
    }
    irq = __get_PRIMASK();
    __disable_irq();
    chassis_move.target_v = target_y;
    target_v_x = target_x;
    chassis_motion_heading = heading;
    if (!moving) {
        /* Neutral means exactly zero even if the projected target was tiny. */
        chassis_move.v_set = 0.0f;
    } else if (command.mode == 4U) {
        chassis_move.v_set = forward * 0.6f;
        mySaturate(&chassis_move.v_set, -1.3f, 1.3f);
    } else {
        slope_following(&forward, &chassis_move.v_set, 10.0f);
    }
    if (moving) chassis_move.x_set = chassis_move.x_filter = 0.0f;
    chassis_motion_active = moving;
    __set_PRIMASK(irq);

    /* Height rate changes the target; releasing the stick holds that height.
     * The same frame zeros XY in height mode, including during small spin. */
    if (chassis_move.recover_flag) {
        leg_target = chassis_move.leg_set;
    } else if (!chassis_move.jump_flag && !step_flag &&
               (command.Speed_Z < -30 || command.Speed_Z > 30)) {
        leg_target += command.Speed_Z / 660.0f * 0.002f;
        mySaturate(&leg_target, Leg_length_min, Leg_length_max);
    }
    mySaturate(&chassis_move.leg_set, Leg_length_min, Leg_length_max);
    /* Normal balance publishes both references in its 3 ms support pair. */
    if (chassis_move.recover_flag || chassis_move.jump_flag || step_flag)
        chassis_move.leg_left_set = chassis_move.leg_right_set = chassis_move.leg_set;
    if (fabsf(chassis_move.last_leg_left_set - chassis_move.leg_left_set) > 0.0001f ||
        fabsf(chassis_move.last_leg_right_set - chassis_move.leg_right_set) > 0.0001f) {
        right.leg_flag = left.leg_flag = 1;
    }
    chassis_move.last_leg_set = chassis_move.leg_set;
    chassis_move.last_leg_left_set = chassis_move.leg_left_set;
    chassis_move.last_leg_right_set = chassis_move.leg_right_set;
    slope_following(&chassis_move.roll_target, &chassis_move.roll_set, 0.008f);
    host_ctrl.last_mode = command.mode;
}

void DR16_task(void)
{
    receive_start(&huart5, rx_buff, sizeof(rx_buff));
    receive_start(&huart10, Referee_buf, sizeof(Referee_buf));
    osDelay(3500);
    while (1) {
        CAN3_Watchdog_Check(); /* Existing bus alarm; not the command deadline. */
        Chassis_Command_Update();
        for (uint8_t i = 0; i < 4; i++) vofa_buf[6 + i] = Can_rx_debugdata[i];
        osDelay(10);
    }
}
