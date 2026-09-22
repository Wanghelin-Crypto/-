#include "gimbal_can_debug.h"

#if GIMBAL_UART6_DEBUG
#include "CAN_receive.h"
#include "gimbal_behaviour.h"
#include "control_port.h"
#include "shoot_fric_trigger.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t rx, rx_failed, rx_ms, rx_id, rx_ide, rx_dlc;
    uint32_t queued, tx_failed, tx_id, tx_status;
    uint32_t filter_status, start_status, notify_status;
    uint8_t data[8], tx_data[8];
} CanDebugBus;

typedef struct {
    uint32_t rx, rx_ms, queued, tx_failed;
    uint32_t enable_attempts, enable_queued, tx_status;
    uint8_t tx_data[8];
    uint8_t data[8];
} CanDebugMotor;

#define DEBUG_ID_CAPACITY 16U
typedef struct {
    uint32_t id, ide, rtr, dlc, count;
} CanDebugId;

static volatile CanDebugBus buses[2];
static volatile CanDebugMotor motors[2];
static volatile CanDebugId received_ids[2][DEBUG_ID_CAPACITY];
static volatile uint32_t id_count[2], id_overflow[2];
static volatile uint32_t control_rx, control_ms, loops, loop_ms;
static char log_buffer[640];
extern Gimbal_s gimbal_direct;

static int BusIndex(CAN_HandleTypeDef *can)
{
    return can == &hcan1 ? 0 : (can == &hcan2 ? 1 : -1);
}

static int MotorIndex(int bus, uint32_t id, int feedback)
{
    if (bus + 1 == GIMBAL_DIRECT_YAW_CAN &&
        id == (feedback ? GIMBAL_DIRECT_YAW_MASTER_ID : GIMBAL_DIRECT_YAW_ID)) return 0;
    if (bus + 1 == GIMBAL_DIRECT_PITCH_CAN &&
        id == (feedback ? GIMBAL_DIRECT_PITCH_MASTER_ID : GIMBAL_DIRECT_PITCH_ID)) return 1;
    return -1;
}

static long Age(uint32_t now, uint32_t count, uint32_t last)
{
    if (count == 0) return -1;
    uint32_t elapsed = now - last;
    return elapsed > 0x7fffffffU ? 0x7fffffffL : (long)elapsed;
}

void GimbalDebugCanInit(CAN_HandleTypeDef *can, HAL_StatusTypeDef filter,
                       HAL_StatusTypeDef start, HAL_StatusTypeDef notify)
{
    int bus = BusIndex(can);
    if (bus < 0) return;
    buses[bus].filter_status = filter;
    buses[bus].start_status = start;
    buses[bus].notify_status = notify;
}

void GimbalDebugRx(CAN_HandleTypeDef *can, HAL_StatusTypeDef status,
                   const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
    int bus = BusIndex(can);
    if (bus < 0) return;
    if (status != HAL_OK) {
        buses[bus].rx_failed++;
        return;
    }
    uint32_t now = HAL_GetTick();
    buses[bus].rx++;
    buses[bus].rx_ms = now;
    buses[bus].rx_id = header->IDE == CAN_ID_STD ? header->StdId : header->ExtId;
    buses[bus].rx_ide = header->IDE;
    buses[bus].rx_dlc = header->DLC;
    for (unsigned i = 0; i < 8; ++i)
        buses[bus].data[i] = i < header->DLC ? data[i] : 0;

    // Record all IDs before checking the expected DM IDs and frame length.
    unsigned slot;
    for (slot = 0; slot < id_count[bus]; ++slot) {
        if (received_ids[bus][slot].id == buses[bus].rx_id &&
            received_ids[bus][slot].ide == header->IDE &&
            received_ids[bus][slot].rtr == header->RTR) break;
    }
    if (slot < DEBUG_ID_CAPACITY) {
        if (slot == id_count[bus]) {
            received_ids[bus][slot].id = buses[bus].rx_id;
            received_ids[bus][slot].ide = header->IDE;
            received_ids[bus][slot].rtr = header->RTR;
            id_count[bus]++;
        }
        received_ids[bus][slot].dlc = header->DLC;
        received_ids[bus][slot].count++;
    } else id_overflow[bus]++;
    if (header->IDE != CAN_ID_STD || header->RTR != CAN_RTR_DATA || header->DLC != 8) return;
    int motor = MotorIndex(bus, header->StdId, 1);
    if (motor >= 0) {
        motors[motor].rx++;
        motors[motor].rx_ms = now;
        for (unsigned i = 0; i < 8; ++i) motors[motor].data[i] = data[i];
    }
    if (bus == 0 && header->StdId == 0x555) {
        control_rx++;
        control_ms = now;
    }
}

void GimbalDebugTx(CAN_HandleTypeDef *can, uint32_t id, HAL_StatusTypeDef status,
                   const uint8_t data[8])
{
    int bus = BusIndex(can);
    if (bus < 0) return;
    buses[bus].tx_id = id;
    buses[bus].tx_status = status;
    for (unsigned i = 0; i < 8; ++i) buses[bus].tx_data[i] = data[i];
    if (status == HAL_OK) buses[bus].queued++;
    else buses[bus].tx_failed++;
    int motor = MotorIndex(bus, id, 0);
    if (motor >= 0) {
        if (status == HAL_OK) motors[motor].queued++;
        else motors[motor].tx_failed++;
        motors[motor].tx_status = status;
        int enable = data[7] == 0xFC;
        for (unsigned i = 0; i < 8; ++i) {
            motors[motor].tx_data[i] = data[i];
            if (i < 7 && data[i] != 0xFF) enable = 0;
        }
        if (enable) {
            motors[motor].enable_attempts++;
            if (status == HAL_OK) motors[motor].enable_queued++;
        }
    }
}

void GimbalDebugLoop(void)
{
    loops++;
    loop_ms = HAL_GetTick();
}

void GimbalDebugBoot(void)
{
    uint32_t tq1 = 1U + (hcan1.Init.TimeSeg1 >> 16) + 1U + (hcan1.Init.TimeSeg2 >> 20) + 1U;
    uint32_t tq2 = 1U + (hcan2.Init.TimeSeg1 >> 16) + 1U + (hcan2.Init.TimeSeg2 >> 20) + 1U;
    int length = snprintf(log_buffer, sizeof(log_buffer),
        "\r\n[BOOT] CLIMBER_PARALLEL_20260920 fw=%08lX baud=%lu 8N1 TX=PG14 RX=PG9\r\n"
        "[CFG] CAN1=%lu CAN2=%lu bps 2006=CAN1/0x%03X R3508=CAN2/0x%03X,%03X "
        "MIT YAW=CAN%u/0x%02X<-0x%02X PITCH=CAN%u/0x%02X<-0x%02X\r\n"
        "[KEY] HAL:0=OK,1=ERROR,2=BUSY,3=TIMEOUT; queued=mailbox only; age=-1 means never\r\n"
        "[KEY] enable=queued/attempts; IDS:SD=standard data,ED=extended data,SR/ER=remote; ID/DLC=count\r\n",
        (unsigned long)control_firmware_id,
        (unsigned long)huart6.Init.BaudRate,
        (unsigned long)(HAL_RCC_GetPCLK1Freq() / (hcan1.Init.Prescaler * tq1)),
        (unsigned long)(HAL_RCC_GetPCLK1Freq() / (hcan2.Init.Prescaler * tq2)),
        (unsigned)(DJI_M1_ID + CONTROL_FEEDER_ESC_ID - 1U),
        (unsigned)(DJI_M1_ID + CONTROL_FRIC_RIGHT_ID - 1U),
        (unsigned)(DJI_M1_ID + CONTROL_FRIC_LEFT_ID - 1U),
        (unsigned)GIMBAL_DIRECT_YAW_CAN, (unsigned)GIMBAL_DIRECT_YAW_ID, (unsigned)GIMBAL_DIRECT_YAW_MASTER_ID,
        (unsigned)GIMBAL_DIRECT_PITCH_CAN, (unsigned)GIMBAL_DIRECT_PITCH_ID, (unsigned)GIMBAL_DIRECT_PITCH_MASTER_ID);
    if (length > 0 && length < (int)sizeof(log_buffer))
        HAL_UART_Transmit(&huart6, (uint8_t *)log_buffer, (uint16_t)length, 100);
}

// Called only by the low-priority test task. DMA owns log_buffer until UART is ready.
void GimbalDebugPoll(void)
{
    static uint32_t last_print, uart_failed;
    static unsigned phase;
    static CanDebugBus bus;
    static CanDebugMotor motor;
    static Motor_s feedback;
    static DjiMotorMeasure_t feeder;
    static DjiMotorMeasure_t friction_right;
    static DjiMotorMeasure_t friction_left;
    static CanDebugId ids[DEBUG_ID_CAPACITY];
    const char * const lec_names[] = {"none", "stuff", "form", "ACK", "bit1", "bit0", "CRC", "software"};
    ControlHeatDiagnostics heat_diag;
    uint32_t now = HAL_GetTick();
    if (now - last_print < 150U || huart6.gState != HAL_UART_STATE_READY) return;
    last_print = now;
    int length;
    uint32_t irq = __get_PRIMASK();
    if (phase == 0) {
        __disable_irq();
        uint32_t count = loops, last_loop = loop_ms;
        ControlDiagnostics control = control_diagnostics;
        heat_diag = control_heat_diagnostics;
        RcRxDiagnostics rx = rc_rx_diagnostics;
        GimbalPitchRc_t pitch = gimbal_pitch_rc;
        now = HAL_GetTick();
        __set_PRIMASK(irq);
        length = snprintf(log_buffer, sizeof(log_buffer),
            "[CTRL] ms=%lu loops=%lu loop_age=%ld source=%u block=%lu fault=%lu enabled=%u stop_seen=%u rc=%u "
            "left=%u right=%u ch=%d,%d,%d,%d frames=%lu bad=%lu rc_age=%ld "
            "imu_age=%lu,%lu home=%u done=%u fail=%u settle=%lu home_ms=%lu "
            "fire=%u gready=%u fric_ready=%u heat_valid=%u busy=%u jam=%u heat=%lu "
            "feeder_cmd=%ld completed=%lu uart_fail=%lu "
            "heat_src=%u hv=%u hl=%u hc=%u hp=%u h7=%u/%u/%u age=%ld n=%lu "
            "ref=%u/%u/%u/%u age=%ld/%ld\r\n",
            (unsigned long)now, (unsigned long)count, Age(now,count,last_loop),
            control.source, (unsigned long)control.block_reason,(unsigned long)control.latched_fault,control.enabled,control.stopped_seen,control.rc_online,
            control.left_switch,control.right_switch,control.ch[0],control.ch[1],control.ch[2],control.ch[3],
            (unsigned long)rx.valid_frames,(unsigned long)rx.invalid_frames,Age(now,rx.valid_frames,rx.last_valid_ms),
            (unsigned long)control.gyro_age_ms,(unsigned long)control.accel_age_ms,
            pitch.homing,pitch.home_complete,pitch.home_failed,(unsigned long)pitch.ready_ms,
            (unsigned long)pitch.home_elapsed_ms,
            (unsigned)control_selector.command.fire,(unsigned)control_gimbal_ready,
            (unsigned)shoot_control.friction_ready,(unsigned)shoot_control.heat_valid,
            (unsigned)shoot_control.busy,(unsigned)shoot_control.jammed,
            (unsigned long)shoot_control.estimated_heat,
            (long)control_feeder_command,(unsigned long)shoot_control.completed,
            (unsigned long)uart_failed,
            (unsigned)heat_diag.source,
            (unsigned)heat_diag.heat,
            (unsigned)heat_diag.limit,
            (unsigned)heat_diag.cooling,
            (unsigned)heat_diag.power,
            (unsigned)heat_diag.h7_heat,
            (unsigned)heat_diag.h7_limit,
            (unsigned)heat_diag.h7_cooling,
            heat_diag.h7_age==0xffffffffU?-1L:(long)heat_diag.h7_age,
            (unsigned long)heat_diag.h7_count,
            (unsigned)heat_diag.referee_heat,
            (unsigned)heat_diag.referee_limit,
            (unsigned)heat_diag.referee_cooling,
            (unsigned)heat_diag.referee_power,
            heat_diag.referee_status_age==0xffffffffU?-1L:(long)heat_diag.referee_status_age,
            heat_diag.referee_heat_age==0xffffffffU?-1L:(long)heat_diag.referee_heat_age);
    } else if (phase <= 2) {
        unsigned index = phase - 1;
        CAN_HandleTypeDef *can = index == 0 ? &hcan1 : &hcan2;
        __disable_irq();
        bus = buses[index];
        uint32_t esr = can->Instance->ESR, tsr = can->Instance->TSR, error = can->ErrorCode;
        now = HAL_GetTick();
        __set_PRIMASK(irq);
        length = snprintf(log_buffer, sizeof(log_buffer),
            "[CAN%u] init=%lu/%lu/%lu queued=%lu tx_fail=%lu tx=0x%03lX hal=%lu free=%lu "
            "txraw=%02X %02X %02X %02X %02X %02X %02X %02X "
            "rx=%lu rx_fail=%lu age=%ld last=0x%03lX ide=%lu dlc=%lu raw=%02X %02X %02X %02X %02X %02X %02X %02X "
            "ESR=%08lX TSR=%08lX err=%08lX BOFF=%lu TEC=%lu REC=%lu LEC=%s\r\n",
            index + 1, (unsigned long)bus.filter_status, (unsigned long)bus.start_status, (unsigned long)bus.notify_status,
            (unsigned long)bus.queued, (unsigned long)bus.tx_failed, (unsigned long)bus.tx_id, (unsigned long)bus.tx_status,
            (unsigned long)HAL_CAN_GetTxMailboxesFreeLevel(can), (unsigned long)bus.rx, (unsigned long)bus.rx_failed,
            bus.tx_data[0], bus.tx_data[1], bus.tx_data[2], bus.tx_data[3],
            bus.tx_data[4], bus.tx_data[5], bus.tx_data[6], bus.tx_data[7],
            Age(now, bus.rx, bus.rx_ms), (unsigned long)bus.rx_id, (unsigned long)bus.rx_ide, (unsigned long)bus.rx_dlc,
            bus.data[0], bus.data[1], bus.data[2], bus.data[3], bus.data[4], bus.data[5], bus.data[6], bus.data[7],
            (unsigned long)esr, (unsigned long)tsr, (unsigned long)error, (unsigned long)((esr >> 2) & 1U),
            (unsigned long)((esr >> 16) & 255U), (unsigned long)((esr >> 24) & 255U), lec_names[(esr >> 4) & 7U]);
    } else if (phase <= 4) {
        unsigned index = phase - 3;
        __disable_irq();
        motor = motors[index];
        feedback = index == 0 ? gimbal_direct.yaw : gimbal_direct.pitch;
        now = HAL_GetTick();
        __set_PRIMASK(irq);
        length = snprintf(log_buffer, sizeof(log_buffer),
            "[%s] CAN%u tx=0x%02X master=0x%02X queued=%lu tx_fail=%lu fb=%lu age=%ld offline=%u state=%u "
            "pos_mrad=%ld vel_mrad_s=%ld torque_mNm=%ld set_mNm=%ld raw=%02X %02X %02X %02X %02X %02X %02X %02X "
            "enable=%lu/%lu tx_hal=%lu txraw=%02X %02X %02X %02X %02X %02X %02X %02X\r\n",
            index == 0 ? "YAW" : "PITCH", (unsigned)feedback.can, (unsigned)feedback.id,
            index == 0 ? (unsigned)GIMBAL_DIRECT_YAW_MASTER_ID : (unsigned)GIMBAL_DIRECT_PITCH_MASTER_ID,
            (unsigned long)motor.queued, (unsigned long)motor.tx_failed, (unsigned long)motor.rx,
            Age(now, motor.rx, motor.rx_ms), (unsigned)feedback.offline, (unsigned)feedback.fdb.state,
            (long)(feedback.fdb.pos * 1000.0f), (long)(feedback.fdb.vel * 1000.0f),
            (long)(feedback.fdb.tor * 1000.0f), (long)(feedback.set.tor * 1000.0f),
            motor.data[0], motor.data[1], motor.data[2], motor.data[3], motor.data[4], motor.data[5], motor.data[6], motor.data[7],
            (unsigned long)motor.enable_queued, (unsigned long)motor.enable_attempts, (unsigned long)motor.tx_status,
            motor.tx_data[0], motor.tx_data[1], motor.tx_data[2], motor.tx_data[3],
            motor.tx_data[4], motor.tx_data[5], motor.tx_data[6], motor.tx_data[7]);
    } else if (phase == 7) {
        __disable_irq();
        feeder = *GetDjiMotorMeasurePoint(1, CONTROL_FEEDER_ESC_ID - 1U);
        friction_right = *GetDjiMotorMeasurePoint(2, CONTROL_FRIC_RIGHT_ID - 1U);
        friction_left = *GetDjiMotorMeasurePoint(2, CONTROL_FRIC_LEFT_ID - 1U);
        now = HAL_GetTick();
        __set_PRIMASK(irq);
        length = snprintf(log_buffer, sizeof(log_buffer),
            "[DJI] 2006(CAN1/0x%03X) ecd=%u rpm=%d curr=%d temp=%u age=%ld; "
            "R3508(CAN2/0x%03X) ecd=%u rpm=%d curr=%d temp=%u age=%ld; "
            "L3508(CAN2/0x%03X) ecd=%u rpm=%d curr=%d temp=%u age=%ld\r\n",
            (unsigned)(DJI_M1_ID + CONTROL_FEEDER_ESC_ID - 1U),
            (unsigned)feeder.ecd, (int)feeder.speed_rpm, (int)feeder.given_current,
            (unsigned)feeder.temperate, Age(now, feeder.last_fdb_time != 0U, feeder.last_fdb_time),
            (unsigned)(DJI_M1_ID + CONTROL_FRIC_RIGHT_ID - 1U),
            (unsigned)friction_right.ecd, (int)friction_right.speed_rpm,
            (int)friction_right.given_current, (unsigned)friction_right.temperate,
            Age(now, friction_right.last_fdb_time != 0U, friction_right.last_fdb_time),
            (unsigned)(DJI_M1_ID + CONTROL_FRIC_LEFT_ID - 1U),
            (unsigned)friction_left.ecd, (int)friction_left.speed_rpm,
            (int)friction_left.given_current, (unsigned)friction_left.temperate,
            Age(now, friction_left.last_fdb_time != 0U, friction_left.last_fdb_time));
    } else {
        unsigned index = phase - 5;
        __disable_irq();
        uint32_t count = id_count[index], overflow = id_overflow[index];
        for (unsigned i = 0; i < count; ++i) ids[i] = received_ids[index][i];
        __set_PRIMASK(irq);
        length = snprintf(log_buffer, sizeof(log_buffer), "[IDS%u] count=%lu overflow=%lu",
                          index + 1, (unsigned long)count, (unsigned long)overflow);
        for (unsigned i = 0; i < count && length > 0 && length < (int)sizeof(log_buffer); ++i) {
            int added = snprintf(log_buffer + length, sizeof(log_buffer) - (unsigned)length,
                " %c%c:0x%03lX/%lu=%lu", ids[i].ide == CAN_ID_STD ? 'S' : 'E',
                ids[i].rtr == CAN_RTR_DATA ? 'D' : 'R', (unsigned long)ids[i].id,
                (unsigned long)ids[i].dlc, (unsigned long)ids[i].count);
            if (added < 0) { length = -1; break; }
            length += added;
        }
        if (length > 0 && length + 2 < (int)sizeof(log_buffer)) {
            memcpy(log_buffer + length, "\r\n", 3);
            length += 2;
        }
    }
    if (length > 0 && length < (int)sizeof(log_buffer)) {
        if (HAL_UART_Transmit_DMA(&huart6, (uint8_t *)log_buffer, (uint16_t)length) != HAL_OK) uart_failed++;
    } else uart_failed++;
    phase = (phase + 1) % 8;
}
#endif
