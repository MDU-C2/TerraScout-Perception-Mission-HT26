#include <algorithm>
#include <cstdarg>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "can.hpp"
#include "cubemars_protocol.hpp"
#include "bms_interface.hpp"
#include "drive_control.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nuc_protocol.hpp"
#include "sbus.hpp"
#include "usb_serial_jtag.hpp"

namespace {

constexpr char TAG[] = "MAIN";
QueueHandle_t rc_input_queue = nullptr;
QueueHandle_t nuc_input_queue = nullptr;
QueueHandle_t telemetry_queue = nullptr;

int discard_usb_log_output(const char *, va_list)
{
  return 0;
}

struct BatteryInput {
  bool fresh = false;
  uint32_t faults = 0;
  int64_t received_us = 0;
  BmsInterface::BatteryStatus sample{};
  bool bus_off = false;
  uint32_t dropped_rx = 0, crc_errors = 0, rejected = 0;
};

bool battery_is_fresh(const BatteryInput & input, int64_t now_us)
{
  return input.fresh && input.received_us > 0 && now_us >= input.received_us &&
    now_us - input.received_us < 1000000;
}

const char * battery_state_name(const BatteryInput & input, int64_t now_us)
{
  return input.received_us <= 0 ? "MISSING" :
    battery_is_fresh(input, now_us) ? "FRESH" : "STALE";
}
QueueHandle_t battery_input_queue = nullptr;

void battery_task(void *)
{
  if (config::BATTERY_CAN_TX_PIN < 0 || config::BATTERY_CAN_RX_PIN < 0) {
    ESP_LOGE("BMS", "Battery CAN pins are not configured");
    vTaskDelete(nullptr);
    return;
  }
  Can can;
  if (can.begin(config::BATTERY_CAN_TX_PIN, config::BATTERY_CAN_RX_PIN,
                config::BATTERY_CAN_BITRATE, 64) != ESP_OK) {
    ESP_LOGE("BMS", "Battery CAN initialization failed");
    vTaskDelete(nullptr);
    return;
  }
  BmsInterface bms(can);
  uint32_t crc_errors = 0, rejected = 0;
  ESP_LOGI("BMS", "Separate battery CAN started: TX=%d RX=%d; protection=%s",
    int(config::BATTERY_CAN_TX_PIN), int(config::BATTERY_CAN_RX_PIN),
    config::BATTERY_PROTECTION_ENABLED ? "ENABLED" : "OBSERVE ONLY");
  while (true) {
    Can::Frame frame;
    if (can.receive(frame, 20) == ESP_OK) {
      const auto result = bms.processFrame(frame, esp_timer_get_time());
      if (result == BmsInterface::Result::CrcMismatch) ++crc_errors;
      if (result == BmsInterface::Result::Rejected) ++rejected;
    }
    BatteryInput input;
    input.fresh = bms.state(esp_timer_get_time()) == BmsInterface::State::Fresh;
    if (const auto *status = bms.latest()) {
      input.faults = status->fault_flags;
      input.received_us = status->received_us;
      input.sample = *status;
    }
    input.bus_off = can.isBusOff();
    input.dropped_rx = can.droppedRx();
    input.crc_errors = crc_errors;
    input.rejected = rejected;
    xQueueOverwrite(battery_input_queue, &input);
  }
}

void sbus_task(void *)
{
  ESP_LOGI(
    "SBUS", "Starting SBUS task on UART%d RX GPIO%d at %d baud",
    static_cast<int>(config::SBUS_UART), static_cast<int>(config::SBUS_RX_PIN),
    config::SBUS_BAUD);
  Sbus sbus(config::SBUS_UART, config::SBUS_RX_PIN);
  SbusFrame frame{};
  ControllerInput input;
  ControllerInputFilter input_filter;
  int64_t last_radio_log_us = 0;
  while (true) {
    if (sbus.read(frame, pdMS_TO_TICKS(100))) {
      input.frame = frame;
      input.received_at_us = sbus.last_frame_time_us();
      const ControllerInput filtered = input_filter.update(input);
      xQueueOverwrite(rc_input_queue, &filtered);
    }
    const int64_t now = esp_timer_get_time();
    if (!config::COMPACT_DRIVE_MONITOR && now - last_radio_log_us >= 1000000) {
      last_radio_log_us = now;
      ESP_LOGI("SBUS", "ch1=%u ch2=%u ch3=%u ch4=%u ch5=%u ch6=%u ch7=%u ch8=%u "
        "ch9=%u ch10=%u ch11=%u ch12=%u ch13=%u ch14=%u ch15=%u ch16=%u "
        "valid=%d lost=%d failsafe=%d age_us=%lld good=%lu bad=%lu ignored_lost=%lu",
        frame.channels[0], frame.channels[1], frame.channels[2], frame.channels[3],
        frame.channels[4], frame.channels[5], frame.channels[6], frame.channels[7],
        frame.channels[8], frame.channels[9], frame.channels[10], frame.channels[11],
        frame.channels[12], frame.channels[13], frame.channels[14], frame.channels[15],
        frame.valid, frame.frame_lost, frame.failsafe,
        static_cast<long long>(sbus.last_frame_time_us() > 0 ? now-sbus.last_frame_time_us() : -1),
        static_cast<unsigned long>(sbus.good_frames()), static_cast<unsigned long>(sbus.bad_windows()),
        static_cast<unsigned long>(input_filter.ignored_lost_frames()));
    }
  }
}

void nuc_task(void *)
{
  UsbSerialJtag usb_serial;
  uint8_t packet[config::NUC_PACKET_SIZE] = {};
  NucInput input;
  NucTelemetry telemetry;
  int64_t last_invalid_log_us = 0;
  int64_t last_command_log_us = 0;
  int64_t last_telemetry_us = 0;

  while (true) {
    if (usb_serial.receive_exact(packet, 1, pdMS_TO_TICKS(10)) == 1 &&
        packet[0] == config::NUC_START_BYTE) {
      if (
        usb_serial.receive_exact(packet + 1, config::NUC_PACKET_SIZE - 1, pdMS_TO_TICKS(20)) !=
          config::NUC_PACKET_SIZE - 1 ||
        nuc_checksum(packet) != packet[config::NUC_PACKET_SIZE - 1]) {
        const int64_t now = esp_timer_get_time();
        if (now - last_invalid_log_us >= 1000000) {
          ESP_LOGW("NUC", "Invalid autonomous command packet");
          last_invalid_log_us = now;
        }
      } else {
        std::memcpy(&input.linear_mm_s, packet + 1, sizeof(input.linear_mm_s));
        std::memcpy(&input.angular_mrad_s, packet + 5, sizeof(input.angular_mrad_s));
        input.received_at_us = esp_timer_get_time();
        xQueueOverwrite(nuc_input_queue, &input);
        if (input.received_at_us - last_command_log_us >= 1000000) {
          ESP_LOGI(
            "NUC", "Received command linear=%ld mm/s angular=%ld mrad/s",
            static_cast<long>(input.linear_mm_s), static_cast<long>(input.angular_mrad_s));
          last_command_log_us = input.received_at_us;
        }
      }
    }

    const int64_t now = esp_timer_get_time();
    if (now - last_telemetry_us >= 100000) {
      xQueueReceive(telemetry_queue, &telemetry, 0);
      const auto response = nuc_encode_telemetry(telemetry);
      if (usb_serial.send(response.data(), response.size()) != response.size()) {
        ESP_LOGW("NUC", "Failed to send wheel/BMS status");
      }
      last_telemetry_us = now;
    }
  }
}

void control_task(void *)
{
  Can can;
  if (can.begin(config::CAN_TX_PIN, config::CAN_RX_PIN, config::CAN_BITRATE) != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize CAN");
    vTaskDelete(nullptr);
    return;
  }

  ControllerInput controller{};
  NucInput nuc{};
  DriveMode mode = DriveMode::DISABLED;
  DriveEnableGate enable_gate;
  ManualRamp manual_ramp;
  ConnectionStopRamp connection_stop;
  MotorErpm last_command{};
  int64_t previous_control_us = esp_timer_get_time();
  int64_t motor_received[4]{};
  uint8_t motor_errors[4]{};
  int32_t motor_erpm[4]{};
  const uint8_t motor_ids[] = {config::MOTOR_FRONT_LEFT, config::MOTOR_REAR_LEFT,
                               config::MOTOR_FRONT_RIGHT, config::MOTOR_REAR_RIGHT};
  int64_t last_display_us = 0;
  BatteryInput battery{};
  const char *previous_battery_state = "MISSING";
  uint32_t previous_battery_faults = 0, previous_crc_errors = 0, previous_rejected = 0;
  bool previous_battery_bus_off = false;
  int64_t send_failure_started_us = 0;
  int64_t last_recovery_attempt_us = 0;
  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t control_period = pdMS_TO_TICKS(50);

  while (true) {
    const DriveMode previous_mode = mode;
    const char *stop_reason = nullptr;
    xQueueReceive(rc_input_queue, &controller, 0);
    const int64_t check_us = esp_timer_get_time();
    const double elapsed_s = (check_us - previous_control_us) / 1000000.0;
    previous_control_us = check_us;
    // Bounded draining keeps bus traffic from monopolizing the control task.
    Can::Frame feedback;
    for (unsigned n = 0; n < 32 && can.receive(feedback, 0) == ESP_OK; ++n) {
      cubemars::Telemetry telemetry;
      if (!cubemars::decode_telemetry(feedback, telemetry)) continue;
      for (unsigned i = 0; i < 4; ++i) {
        if (telemetry.motor_id == motor_ids[i]) {
          motor_received[i] = check_us;
          motor_errors[i] = telemetry.error_code;
          motor_erpm[i] = telemetry.motor_erpm;
        }
      }
    }
    bool motor_fault = can.isBusOff();
    for (unsigned i = 0; i < 4; ++i) {
      motor_fault = motor_fault || motor_errors[i] != 0 || motor_received[i] == 0 ||
        check_us - motor_received[i] >= config::MOTOR_FEEDBACK_TIMEOUT_US;
    }
    xQueueReceive(battery_input_queue, &battery, 0);
    if (config::BATTERY_CAN_ENABLED) {
      const char *state = battery_state_name(battery, check_us);
      if (std::strcmp(state, previous_battery_state) != 0 ||
          battery.faults != previous_battery_faults ||
          battery.bus_off != previous_battery_bus_off ||
          battery.crc_errors != previous_crc_errors || battery.rejected != previous_rejected) {
        ESP_LOGW("EVENT", "BATTERY %s -> %s faults=0x%08lX bus_off=%d CRC_errors=%lu rejected=%lu; protection=%s",
          previous_battery_state, state, static_cast<unsigned long>(battery.faults),
          battery.bus_off, static_cast<unsigned long>(battery.crc_errors),
          static_cast<unsigned long>(battery.rejected),
          config::BATTERY_PROTECTION_ENABLED ? "ENABLED" : "OBSERVE ONLY");
        previous_battery_state = state;
        previous_battery_faults = battery.faults;
        previous_battery_bus_off = battery.bus_off;
        previous_crc_errors = battery.crc_errors;
        previous_rejected = battery.rejected;
      }
    }
    const bool battery_fault = config::BATTERY_CAN_ENABLED && config::BATTERY_PROTECTION_ENABLED &&
      (!battery_is_fresh(battery, check_us) || battery.faults != 0 || battery.bus_off);
    if (motor_fault || battery_fault) enable_gate.reset();
    mode = (motor_fault || battery_fault) ? DriveMode::DISABLED : enable_gate.update(controller);
    if (previous_mode != DriveMode::DISABLED && mode == DriveMode::DISABLED) {
      const int64_t age = check_us - controller.received_at_us;
      stop_reason = can.isBusOff() ? "CAN BUS OFF" : motor_fault ? "MOTOR FEEDBACK/FAULT" :
        battery_fault ? "BATTERY" : !controller.frame.valid ? "INVALID RC FRAME" :
        controller.frame.failsafe ? "RC FAILSAFE" : controller.frame.frame_lost ? "RC FRAME LOST" :
        controller.received_at_us <= 0 || age < 0 || age >= config::CONTROLLER_INPUT_TIMEOUT_US ?
        "RC TIMEOUT" : "MODE SWITCH / REARM REQUIRED";
    }
    if (mode != DriveMode::MANUAL) manual_ramp.reset();
    // Cache the newest NUC packet; receiving nothing does not erase a command.
    xQueueReceive(nuc_input_queue, &nuc, 0);

    // Only loss of a command source starts the bounded ramp. SB OFF and
    // hardware/telemetry faults always take priority and cancel it.
    bool connection_lost = previous_mode != DriveMode::DISABLED &&
      !controller_input_fresh(controller, check_us);
    const bool explicit_off = controller_input_fresh(controller, check_us) &&
      mode_from_controller(controller) == DriveMode::DISABLED;
    const bool immediate_stop = motor_fault || battery_fault || explicit_off;
    if (immediate_stop) connection_stop.reset();
    MotorErpm command{};
    SendFailure first_failure;
    switch (mode) {
      case DriveMode::DISABLED:
        command = {};
        break;
      case DriveMode::MANUAL: {
        WheelVelocities wheels;
        if (!manual_wheel_velocities(
              controller.frame.channels[config::SBUS_THROTTLE_CHANNEL],
              controller.frame.channels[config::SBUS_STEERING_CHANNEL], wheels)) {
          mode = DriveMode::DISABLED;
          enable_gate.reset();
          stop_reason = "INVALID MANUAL CHANNELS";
          ESP_LOGW(TAG, "Invalid manual channel values; sending zero");
          manual_ramp.reset();
        }
        wheels = manual_ramp.update(wheels, elapsed_s);
        command = motor_erpm_from_wheels(wheels);
        break;
      }
      case DriveMode::AUTONOMOUS:
        if (nuc_input_fresh(nuc, esp_timer_get_time())) {
          autonomous_twist_to_erpm(
            nuc.linear_mm_s, nuc.angular_mrad_s, command.left, command.right);
        } else {
          stop_reason = "NUC COMMAND TIMEOUT";
          ESP_LOGW(TAG, "Autonomous command missing or stale; starting bounded stop");
          connection_lost = true;
          mode = DriveMode::DISABLED;
          enable_gate.reset();
          command = {};
        }
        break;
    }

    if (connection_lost && !immediate_stop && !connection_stop.active()) {
      connection_stop.start(last_command, check_us);
      ESP_LOGW("DRIVE", "CONNECTION STOP: %lld ms command ramp to zero; rearm required",
        static_cast<long long>(config::CONNECTION_STOP_DURATION_US / 1000));
    }
    if (connection_stop.active()) {
      mode = DriveMode::DISABLED;
      enable_gate.reset();
      manual_ramp.reset();
      command = connection_stop.update(check_us);
      if (!connection_stop.active()) {
        ESP_LOGW("DRIVE", "CONNECTION STOP complete: zero commanded; SB OFF/neutral required");
      }
    }
    command.left = std::clamp(command.left, -config::MAX_MOTOR_ERPM, config::MAX_MOTOR_ERPM);
    command.right = std::clamp(command.right, -config::MAX_MOTOR_ERPM, config::MAX_MOTOR_ERPM);
    bool send_succeeded = send_drive_erpm(can, command.left, command.right, first_failure);
    if (send_succeeded) last_command = command;
    else {
      // Never continue a nonzero ramp after any enqueue failure.
      connection_stop.reset();
      last_command = {};
      stop_reason = "CAN SEND FAILED";
      mode = DriveMode::DISABLED;
      enable_gate.reset();
    }

    const int64_t now_us = esp_timer_get_time();
    bool recovery_needed = can.isBusOff();

    if (send_succeeded) {
      send_failure_started_us = 0;
    } else if (send_failure_started_us == 0) {
      ESP_LOGE("CAN", "Send failed: motor=%u error=%s", first_failure.motor_id,
               esp_err_to_name(first_failure.error));
      send_failure_started_us = now_us;
    } else if (
      now_us - send_failure_started_us >= config::CAN_SEND_FAILURE_TIMEOUT_US) {
      stop_reason = "PERSISTENT CAN SEND FAILURE";
      ESP_LOGE("CAN", "Persistent send failure: motor=%u error=%s", first_failure.motor_id,
               esp_err_to_name(first_failure.error));
      can.logDiagnostics();
      mode = DriveMode::DISABLED;
      enable_gate.reset();
      send_failure_started_us = 0;
      recovery_needed = true;
    }

    if (recovery_needed && now_us - last_recovery_attempt_us >= 1000000) {
      mode = DriveMode::DISABLED;
      enable_gate.reset();
      manual_ramp.reset();
      connection_stop.reset();
      last_command = {};
      // Neither old telemetry nor old autonomous commands may authorize motion
      // on the new node. The next loop must obtain fresh motor feedback.
      for (unsigned i = 0; i < 4; ++i) { motor_received[i] = 0; motor_errors[i] = 0; }
      nuc = NucInput{};
      stop_reason = "CAN RESTART; REARM REQUIRED";
      ESP_LOGW("CAN", "Restarting CAN; discarding pending commands and feedback");
      const esp_err_t recovery_error = can.recover();
      if (recovery_error != ESP_OK) {
        ESP_LOGE("CAN", "CAN restart failed: %s; driving remains blocked",
                 esp_err_to_name(recovery_error));
      } else {
        ESP_LOGW("CAN", "CAN restarted; wait for all motors, centre sticks, select SB OFF then MANUAL");
      }
      last_recovery_attempt_us = now_us;
      send_failure_started_us = 0;
      send_succeeded = false;
    }

    if (!send_succeeded) manual_ramp.reset();
    if (previous_mode != mode) {
      ESP_LOGW("DRIVE", "MODE %s -> %s; reason=%s; RC age_us=%lld valid=%d lost=%d failsafe=%d battery_fault=%d bus_off=%d",
        mode_name(previous_mode), mode_name(mode), stop_reason ? stop_reason : "SWITCH / ENABLE GATE",
        static_cast<long long>(now_us-controller.received_at_us), controller.frame.valid,
        controller.frame.frame_lost, controller.frame.failsafe, battery_fault, can.isBusOff());
      if (mode == DriveMode::DISABLED) {
        for (unsigned i=0; i<4; ++i) {
          ESP_LOGW("DRIVE", "Motor %u feedback_age_us=%lld fault_byte=0x%02X (%s)",
            motor_ids[i], static_cast<long long>(motor_received[i] > 0 ? now_us-motor_received[i] : -1),
            motor_errors[i], cubemars::describe_error(motor_errors[i]));
        }
      }
    }


    if (now_us - last_display_us >= (config::COMPACT_DRIVE_MONITOR ? 1000000 : 500000)) {
      last_display_us = now_us;
      const auto throttle = controller.frame.channels[config::SBUS_THROTTLE_CHANNEL];
      const auto steering = controller.frame.channels[config::SBUS_STEERING_CHANNEL];
      const auto sw = controller.frame.channels[config::SBUS_MODE_CHANNEL];
      const bool radio_ok = controller.frame.valid && !controller.frame.failsafe &&
        !controller.frame.frame_lost && controller.received_at_us > 0 &&
        now_us >= controller.received_at_us &&
        now_us - controller.received_at_us < config::CONTROLLER_INPUT_TIMEOUT_US;
      const bool neutral =
        std::abs(static_cast<int>(throttle) - config::SBUS_CHANNEL_MID) <= config::SBUS_THROTTLE_DEADBAND &&
        std::abs(static_cast<int>(steering) - config::SBUS_CHANNEL_MID) <= config::SBUS_STEERING_DEADBAND;
      const char *reason = connection_stop.active() ? "DECELERATING: CONNECTION LOST" : !radio_ok ? "RADIO LOST/FAILSAFE" : can.isBusOff() ? "CAN BUS OFF" :
        !send_succeeded ? "CAN SEND FAILED" : motor_fault ? "MOTOR FEEDBACK/FAULT" :
        battery_fault ? "BATTERY" : mode != DriveMode::DISABLED ? "ENABLED" :
        sw < 600 ? "SB DISABLED" : !neutral ? "CENTRE STICKS, THEN SB DISABLED" :
        "SELECT SB DISABLED BEFORE REARMING";
      char motor_states[5]{};
      for (unsigned i = 0; i < 4; ++i) {
        motor_states[i] = motor_received[i] > 0 &&
          now_us - motor_received[i] < config::MOTOR_FEEDBACK_TIMEOUT_US ?
          (motor_errors[i] ? 'F' : 'Y') : '-';
      }
      if (config::COMPACT_DRIVE_MONITOR) {
        ESP_LOGI("DRIVE", "%s | %s | RADIO %s | SB=%s T=%u S=%u Neutral=%s | Motors 1/3/2/4=%s",
          mode_name(mode), reason, radio_ok ? "OK" : "LOST/FAILSAFE",
          sw < 600 ? "OFF" : sw < 1400 ? "MANUAL" : sw < 2000 ? "AUTO" : "INVALID",
          unsigned(throttle), unsigned(steering), neutral ? "YES" : "NO", motor_states);
        if (battery.received_us > 0) {
          const auto &sample = battery.sample;
          const auto cells = std::minmax_element(sample.cell_voltages_mv.begin(), sample.cell_voltages_mv.end());
          ESP_LOGI("BATTERY", "%s | %.2f V | %u%% | %d C | %.2f A | Faults=0x%08lX | OBSERVE ONLY%s",
            battery_state_name(battery, now_us), sample.pack_voltage_mv / 1000.0,
            unsigned(sample.charge_pct), int(sample.temperature_c), sample.current_ma / 1000.0,
            static_cast<unsigned long>(battery.faults),
            battery_is_fresh(battery, now_us) ? "" : " | LAST VALID VALUES");
          ESP_LOGI("CELLS", "%u..%u mV | Diff=%u mV | Battery age=%lld ms bus_off=%d dropped=%lu",
            unsigned(*cells.first), unsigned(*cells.second), unsigned(*cells.second - *cells.first),
            static_cast<long long>((now_us-battery.received_us) / 1000),
            battery.bus_off, static_cast<unsigned long>(battery.dropped_rx));
        } else {
          ESP_LOGI("BATTERY", "MISSING | No valid battery sample | bus_off=%d dropped=%lu | OBSERVE ONLY",
            battery.bus_off, static_cast<unsigned long>(battery.dropped_rx));
        }
      } else {
        ESP_LOGI("DRIVE", "%s | %s | SB=%s T=%u S=%u Neutral=%s | Motors 1/3/2/4=%s",
          mode == DriveMode::DISABLED || !send_succeeded ? "BLOCKED" : "ENABLED",
          reason, sw < 600 ? "OFF" : sw < 1400 ? "MANUAL" : sw < 2000 ? "AUTO" : "INVALID",
          unsigned(throttle), unsigned(steering), neutral ? "YES" : "NO", motor_states);
      }
    }

    NucTelemetry status;
    status.mode = static_cast<uint8_t>(mode);
    for (unsigned i = 0; i < 4; ++i) {
      status.motor_erpm[i] = motor_erpm[i];
      status.motor_errors[i] = motor_errors[i];
      if (motor_received[i] > 0 &&
          now_us >= motor_received[i] &&
          now_us - motor_received[i] < config::MOTOR_FEEDBACK_TIMEOUT_US) {
        status.motor_valid_mask |= static_cast<uint8_t>(1U << i);
      }
    }
    status.bms_available = battery.received_us > 0;
    status.bms_fresh = battery_is_fresh(battery, now_us);
    status.battery = battery.sample;
    xQueueOverwrite(telemetry_queue, &status);

    vTaskDelayUntil(&last_wake, control_period);
  }
}

}  // namespace

extern "C" void app_main(void)
{
  esp_log_set_vprintf(discard_usb_log_output);
  rc_input_queue = xQueueCreate(1, sizeof(ControllerInput));
  nuc_input_queue = xQueueCreate(1, sizeof(NucInput));
  telemetry_queue = xQueueCreate(1, sizeof(NucTelemetry));
  battery_input_queue = xQueueCreate(1, sizeof(BatteryInput));
  if (rc_input_queue == nullptr || nuc_input_queue == nullptr || telemetry_queue == nullptr ||
      battery_input_queue == nullptr) {
    ESP_LOGE(TAG, "Failed to create input queues");
    return;
  }

  if (config::BATTERY_CAN_ENABLED &&
      xTaskCreate(battery_task, "battery_task", 4096, nullptr, 4, nullptr) != pdPASS) {
    ESP_LOGE(TAG, "Failed to create battery task");
    if (config::BATTERY_PROTECTION_ENABLED) return;
  }

  if (
    xTaskCreate(sbus_task, "sbus_task", 4096, nullptr, 6, nullptr) != pdPASS ||
    xTaskCreate(nuc_task, "nuc_task", 4096, nullptr, 5, nullptr) != pdPASS ||
    xTaskCreate(control_task, "control_task", 4096, nullptr, 7, nullptr) != pdPASS) {
    ESP_LOGE(TAG, "Failed to create one or more tasks");
    return;
  }
  ESP_LOGI(TAG, "All firmware tasks started");
}
