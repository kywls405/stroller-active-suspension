#ifndef UNO_UART_PROTOCOL_H
#define UNO_UART_PROTOCOL_H

#include <stdint.h>

/* Full-duplex STM32 <-> Arduino framed UART protocol. */
#define UNO_PROTOCOL_SOF_1                    0xA5U
#define UNO_PROTOCOL_SOF_2                    0x5AU
#define UNO_PROTOCOL_VERSION                  0x01U
#define UNO_PACKET_STM32_TELEMETRY            0x10U
#define UNO_PACKET_ARDUINO_CONTROL             0x20U
#define UNO_TELEMETRY_PAYLOAD_SIZE            140U
#define UNO_TELEMETRY_FRAME_SIZE              148U
#define UNO_CONTROL_PAYLOAD_SIZE               36U
#define UNO_CONTROL_FRAME_SIZE                 44U
#define UNO_CONTROL_AUTONOMY_MARKER             0xA7U
#define UNO_CONTROL_OVERRIDE_FLAG               0x01U

/*
 * Frame: SOF(2), version(1), type(1), payload_length_le(2), payload(140),
 * CRC16-CCITT_le(2). CRC covers version through the final payload byte.
 *
 * Payload fields, in order:
 * u32 sequence, u32 timestamp_us,
 * u8 app_state, u8 control_mode, u16 fault_code,
 * f32 chassis_accel[3], f32 chassis_gyro[3], f32 chassis_rpy[3],
 * All motor arrays use MotorId order: FL(0), FR(1), RL(2), RR(3).
 * motor_duty is MotorState.applied_command, not the pre-driver request.
 * f32 motor_duty[4], i32 encoder_count[4], f32 encoder_speed_cps[4],
 * i32 motor_target[4], i32 position_error[4],
 * u8 motor_enabled[4], u8 limit_active[4],
 * u16 control_loop_us, u16 telemetry_drop_count.
 */

/*
 * Arduino -> STM32 control payload:
 * u32 sequence, u32 arduino_uptime_ms,
 * u8 active_enabled, u8 seat_imu_valid, u8 override_flags, u8 autonomy_marker,
 * marker=0xA7: flag bit0 means explicit web override; flag=0 means local AUTO.
 * Legacy reserved=0 is interpreted as an explicit override (fail closed).
 * f32 seat_accel_mps2[3], f32 seat_gyro_rads[3].
 */

#endif /* UNO_UART_PROTOCOL_H */
