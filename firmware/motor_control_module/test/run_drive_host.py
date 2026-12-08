"""Run drive freshness/encoding/limit tests without ESP-IDF or motors."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="terrascout-drive-") as directory:
    tmp = Path(directory)
    for name in ("drive_control.hpp", "cubemars_protocol.hpp", "config.h", "nuc_protocol.hpp", "bms_interface.hpp"):
        subfolder = "control" if name == "drive_control.hpp" else "protocols" if name != "config.h" else ""
        shutil.copy(root / "include" / subfolder / name, tmp / name)
    for name in ("drive_control.cpp", "cubemars_protocol.cpp"):
        subfolder = "control" if name == "drive_control.cpp" else "protocols"
        shutil.copy(root / "src" / subfolder / name, tmp / name)
    (tmp / "driver").mkdir()
    (tmp / "driver/gpio.h").write_text("""#pragma once
using gpio_num_t=int;
enum {GPIO_NUM_4=4,GPIO_NUM_5=5,GPIO_NUM_6=6,GPIO_NUM_7=7,GPIO_NUM_17=17,GPIO_NUM_18=18,GPIO_NUM_22=22};
""")
    (tmp / "driver/uart.h").write_text("""#pragma once
using uart_port_t=int; enum {UART_NUM_0=0,UART_NUM_1=1};
""")
    (tmp / "driver/usb_serial_jtag.h").write_text("""#pragma once
#include <cstddef>
#include <cstdint>
#include "freertos/FreeRTOS.h"
struct usb_serial_jtag_driver_config_t {uint32_t tx_buffer_size;uint32_t rx_buffer_size;};
int usb_serial_jtag_driver_install(usb_serial_jtag_driver_config_t*);
int usb_serial_jtag_driver_uninstall();
int usb_serial_jtag_read_bytes(void*,uint32_t,TickType_t);
int usb_serial_jtag_write_bytes(const void*,size_t,TickType_t);
""")
    (tmp / "esp_err.h").write_text("""#pragma once
#include <cstdlib>
#define ESP_ERROR_CHECK(call) do { if ((call) != 0) std::abort(); } while(0)
""")
    (tmp / "can.hpp").write_text("""#pragma once
#include <cstdint>
#include <vector>
using esp_err_t=int;
constexpr int ESP_OK=0, ESP_ERR_TIMEOUT=1, ESP_ERR_INVALID_ARG=2, ESP_ERR_NOT_SUPPORTED=3;
inline const char* esp_err_to_name(int) {return "stub";}
class Can {public:
struct Frame {uint32_t id=0;bool extended=false;bool rtr=false;
uint8_t dlc=0;uint8_t data[8]{};};
std::vector<Frame> sent;
inline static std::vector<Frame> all_sent;
inline static int (*on_receive)(Frame&)=nullptr;
inline static bool fail_send=false;
int send(const Frame& f,int){sent.push_back(f);all_sent.push_back(f);return fail_send?ESP_ERR_TIMEOUT:ESP_OK;}
int begin(int,int,uint32_t,unsigned=16){return ESP_OK;}
int receive(Frame& f,uint32_t){return on_receive?on_receive(f):ESP_ERR_TIMEOUT;}
bool isBusOff() const {return false;}
unsigned droppedRx() const {return 0;}
int recover(){return ESP_OK;}
void logDiagnostics(){}
};
""")
    (tmp / "sbus.hpp").write_text("""#pragma once
#include "config.h"
struct SbusFrame {uint16_t channels[16]{};bool valid=false;
bool frame_lost=false;bool failsafe=false;};
class Sbus {public:Sbus(int,int){} bool read(SbusFrame&,int){return false;}
int64_t last_frame_time_us()const{return 0;}
unsigned good_frames()const{return 0;} unsigned bad_windows()const{return 0;}};
""")
    (tmp / "esp_log.h").write_text("""#pragma once
#include <cstdarg>
using vprintf_like_t = int (*)(const char*, va_list);
inline vprintf_like_t esp_log_set_vprintf(vprintf_like_t output) { return output; }
#define ESP_LOGW(...) do {} while(0)
#define ESP_LOGI(...) do {} while(0)
#define ESP_LOGE(...) do {} while(0)
""")
    (tmp / "usb_serial_jtag.hpp").write_text("""#pragma once
#include <cstddef>
#include <cstdint>
#include "freertos/FreeRTOS.h"
class UsbSerialJtag {
public:
    int receive_exact(uint8_t*, size_t, TickType_t) { return 0; }
    int send(const uint8_t*, size_t) { return 0; }
};
""")
    (tmp / "freertos").mkdir()
    (tmp / "freertos/FreeRTOS.h").write_text("""#pragma once
using QueueHandle_t=void*; using TickType_t=unsigned;
constexpr int pdTRUE=1,pdPASS=1;
inline unsigned pdMS_TO_TICKS(unsigned n){return n;}
inline void* xQueueCreate(unsigned,unsigned){return nullptr;}
inline int (*test_queue_read)(void*,void*,unsigned)=nullptr;
inline int xQueueReceive(void*q,void*v,unsigned t){return test_queue_read?test_queue_read(q,v,t):0;}
inline int xQueueOverwrite(void*,const void*){return 1;}
inline unsigned xTaskGetTickCount(){return 0;}
inline void vTaskDelete(void*){}
inline void (*test_tick)()=nullptr;
inline void vTaskDelayUntil(unsigned*,unsigned){if(test_tick)test_tick();}
inline int xTaskCreate(void(*)(void*),const char*,unsigned,void*,unsigned,void*){return 1;}
""")
    for name in ("queue.h", "task.h"):
        (tmp / "freertos" / name).write_text('#include "FreeRTOS.h"\n')
    (tmp / "esp_timer.h").write_text("""#pragma once
#include <cstdint>
extern int64_t test_now;
inline int64_t esp_timer_get_time(){return test_now;}
""")
    (tmp / "test.cpp").write_text(r'''
#include "drive_control.hpp"
#include "nuc_protocol.hpp"
#include <cassert>
#include <cmath>
#include <limits>
int64_t test_now=1000;
static int32_t value(const Can::Frame &f) {
    const uint32_t raw=(uint32_t(f.data[0])<<24)|(uint32_t(f.data[1])<<16)|
                       (uint32_t(f.data[2])<<8)|f.data[3];
    return static_cast<int32_t>(raw);
}
int main() {
    NucTelemetry telemetry{};
    telemetry.mode=2; telemetry.motor_valid_mask=0x0F;
    telemetry.motor_erpm={-1000,-900,1100,1000};
    telemetry.motor_errors={0,1,0,0};
    telemetry.bms_available=true; telemetry.bms_fresh=true;
    telemetry.battery.pack_voltage_mv=48000;
    telemetry.battery.current_ma=-3000;
    telemetry.battery.temperature_c=27;
    telemetry.battery.charge_pct=75;
    telemetry.battery.cycle_count=120;
    telemetry.battery.health_pct=95;
    telemetry.battery.cell_voltages_mv.fill(3900);
    telemetry.battery.design_capacity_mah=10000;
    telemetry.battery.remaining_capacity_mah=7500;
    telemetry.battery.fault_flags=0x1004;
    const auto status=nuc_encode_telemetry(telemetry);
    assert(status.size()==NUC_TELEMETRY_PACKET_SIZE && status[0]==0x5A);
    assert(status[1]==2 && status[2]==0x0F);
    assert(status[3]==0x18 && status[4]==0xFC && status[5]==0xFF && status[6]==0xFF);
    assert(status[19]==0 && status[20]==1 && status[23]==1 && status[24]==1);
    assert(status[25]==0x80 && status[26]==0xBB);
    assert(status[27]==0x48 && status[28]==0xF4 && status[29]==0xFF && status[30]==0xFF);
    assert(status[39]==0x3C && status[40]==0x0F);
    assert(status[67]==0x04 && status[68]==0x10 && status[69]==0 && status[70]==0);
    uint8_t status_checksum=0;
    for(unsigned i=0;i<status.size()-1;++i) status_checksum^=status[i];
    assert(status[status.size()-1]==status_checksum);

    ControllerInput rc{};
    rc.frame.valid=true; rc.received_at_us=1000;
    rc.frame.channels[config::SBUS_MODE_CHANNEL]=992;
    assert(mode_from_controller(rc)==DriveMode::MANUAL);
    test_now=1000+config::CONTROLLER_INPUT_TIMEOUT_US;
    assert(mode_from_controller(rc)==DriveMode::DISABLED); // no new frame

    NucInput nuc{};
    assert(!nuc_input_fresh(nuc,1000));
    nuc.received_at_us=1000;
    assert(nuc_input_fresh(nuc,1000));
    assert(nuc_input_fresh(nuc,1000+config::NUC_INPUT_TIMEOUT_US-1));
    assert(!nuc_input_fresh(nuc,1000+config::NUC_INPUT_TIMEOUT_US));
    assert(!nuc_input_fresh(nuc,999));
    nuc.received_at_us=-1;
    assert(!nuc_input_fresh(nuc,1000));

    Can can; SendFailure failure;
    assert(send_drive_erpm(can,std::numeric_limits<int32_t>::max(),
                           std::numeric_limits<int32_t>::min(),failure));
    assert(can.sent.size()==4);
    for(unsigned i=0;i<4;++i)
        assert(value(can.sent[i])==(i<2?config::MAX_MOTOR_ERPM:-config::MAX_MOTOR_ERPM));
    can.sent.clear();
    // Exercise the same age gate and zero-output path used by control_task.
    nuc.linear_mm_s=100; nuc.angular_mrad_s=-250; nuc.received_at_us=1000;
    const int64_t times[]={1001,1050,1000+config::NUC_INPUT_TIMEOUT_US};
    for(const auto now:times) {
        const bool fresh=nuc_input_fresh(nuc,now);
        int32_t left=0, right=0;
        if(fresh) autonomous_twist_to_erpm(nuc.linear_mm_s,nuc.angular_mrad_s,left,right);
        assert(send_drive_erpm(can,left,right,failure));
        assert(value(can.sent[can.sent.size()-4])==left);
        assert(value(can.sent.back())==right);
    }
    can.sent.clear();
    int32_t left=0, right=0;
    autonomous_twist_to_erpm(1000,0,left,right);
    assert(left>0 && right<0 && left==-right);
    autonomous_twist_to_erpm(0,1000,left,right);
    assert(left>0 && right>0);
    autonomous_twist_to_erpm(100000,0,left,right);
    const int32_t straight_left=left, straight_right=right;
    autonomous_twist_to_erpm(1000,0,left,right);
    assert(left==straight_left && right==straight_right);
    autonomous_twist_to_erpm(1000,1000,left,right);
    const double expected_ratio =
        (1000.0+config::WHEEL_SEPARATION_M*1000.0/2.0) /
        (1000.0-config::WHEEL_SEPARATION_M*1000.0/2.0);
    assert(std::abs(static_cast<double>(left)/right+expected_ratio)<0.001);
    assert(left > config::MANUAL_MAX_MOTOR_ERPM);
    const int32_t turn_left=left, turn_right=right;
    autonomous_twist_to_erpm(2147483647,2147483647,left,right);
    assert(left==turn_left && right==turn_right); // body limits apply before mixing
    assert(send_drive_erpm(can,left,right,failure));
    assert(value(can.sent.back())==right); // output does not clip the outside wheel
    ConnectionStopRamp fast_stop;
    fast_stop.start({left,right},1000);
    assert(fast_stop.update(1000).right==right);
    assert(fast_stop.update(301000).right==0);
    autonomous_twist_to_erpm(-1000,-1000,left,right);
    assert(left==-turn_left && right==-turn_right);
    can.sent.clear();
    assert(send_drive(can,0.1,0.1,failure));
    assert(value(can.sent[0])<0 && value(can.sent[2])>0);

    DriveEnableGate gate;
    rc.frame.frame_lost=false; rc.frame.failsafe=false;
    test_now=1000; rc.received_at_us=1000;
    rc.frame.channels[config::SBUS_THROTTLE_CHANNEL]=config::SBUS_CHANNEL_MID;
    rc.frame.channels[config::SBUS_STEERING_CHANNEL]=config::SBUS_CHANNEL_MID;
    rc.frame.channels[config::SBUS_MODE_CHANNEL]=992;
    assert(gate.update(rc)==DriveMode::DISABLED); // boot in manual cannot arm
    rc.frame.channels[config::SBUS_MODE_CHANNEL]=172;
    assert(gate.update(rc)==DriveMode::DISABLED); // disable + neutral arms
    rc.frame.channels[config::SBUS_MODE_CHANNEL]=992;
    assert(gate.update(rc)==DriveMode::MANUAL);
    rc.frame.channels[config::SBUS_MODE_CHANNEL]=1811;
    assert(gate.update(rc)==DriveMode::DISABLED); // no direct manual -> auto
    assert(gate.update(rc)==DriveMode::DISABLED);
    rc.frame.channels[config::SBUS_MODE_CHANNEL]=172;
    gate.update(rc);
    rc.frame.channels[config::SBUS_MODE_CHANNEL]=1811;
    assert(gate.update(rc)==DriveMode::AUTONOMOUS);
    test_now=201000;
    assert(gate.update(rc)==DriveMode::DISABLED);
    test_now=202000;rc.received_at_us=202000;
    assert(gate.update(rc)==DriveMode::DISABLED); // reconnect does not rearm

    // Receiver filtering is independent of CAN and does not change stop ramps.
    ControllerInputFilter filter;
    DriveEnableGate filtered_gate;
    ControllerInput sample{};
    sample.frame.valid=true;
    sample.frame.channels[config::SBUS_THROTTLE_CHANNEL]=config::SBUS_CHANNEL_MID;
    sample.frame.channels[config::SBUS_STEERING_CHANNEL]=config::SBUS_CHANNEL_MID;
    sample.frame.channels[config::SBUS_MODE_CHANNEL]=172;
    sample.received_at_us=test_now=1000;
    auto filtered=filter.update(sample);
    assert(filtered_gate.update(filtered)==DriveMode::DISABLED);
    sample.frame.channels[config::SBUS_MODE_CHANNEL]=992;
    sample.frame.channels[config::SBUS_THROTTLE_CHANNEL]=1500;
    sample.received_at_us=test_now=2000;
    filtered=filter.update(sample);
    assert(filtered_gate.update(filtered)==DriveMode::MANUAL);
    sample.frame.frame_lost=true;
    sample.frame.channels[config::SBUS_MODE_CHANNEL]=1811;
    sample.frame.channels[config::SBUS_THROTTLE_CHANNEL]=172;
    for(int i=1;i<=20;++i) {
        sample.received_at_us=test_now=2000+i*9000;
        filtered=filter.update(sample);
        assert(filtered.received_at_us==2000);
        assert(filtered.frame.channels[config::SBUS_THROTTLE_CHANNEL]==1500);
        assert(filtered.frame.channels[config::SBUS_MODE_CHANNEL]==992);
        assert(filtered_gate.update(filtered)==DriveMode::MANUAL);
    }
    assert(filter.ignored_lost_frames()==20);
    test_now=2000+config::CONTROLLER_INPUT_TIMEOUT_US-1;
    assert(filtered_gate.update(filtered)==DriveMode::MANUAL);
    ++test_now;
    assert(filtered_gate.update(filtered)==DriveMode::DISABLED); // exact age boundary
    sample.frame.frame_lost=false;
    sample.frame.channels[config::SBUS_MODE_CHANNEL]=992;
    sample.received_at_us=++test_now;
    filtered=filter.update(sample);
    assert(filtered_gate.update(filtered)==DriveMode::DISABLED); // no automatic resume
    sample.frame.channels[config::SBUS_MODE_CHANNEL]=172;
    sample.frame.channels[config::SBUS_THROTTLE_CHANNEL]=config::SBUS_CHANNEL_MID;
    sample.received_at_us=++test_now;
    filtered_gate.update(filter.update(sample));
    sample.frame.channels[config::SBUS_MODE_CHANNEL]=992;
    sample.received_at_us=++test_now;
    assert(filtered_gate.update(filter.update(sample))==DriveMode::MANUAL);
    // Recovery before the timeout leaves driving enabled.
    sample.frame.frame_lost=true;
    sample.received_at_us=++test_now;
    assert(filtered_gate.update(filter.update(sample))==DriveMode::MANUAL);
    sample.frame.frame_lost=false;
    sample.received_at_us=++test_now;
    assert(filtered_gate.update(filter.update(sample))==DriveMode::MANUAL);
    // Failsafe wins even if lost is also set, and cannot be hidden by a newer frame.
    sample.frame.frame_lost=true; sample.frame.failsafe=true;
    sample.received_at_us=++test_now;
    assert(filtered_gate.update(filter.update(sample))==DriveMode::DISABLED);
    sample.frame.frame_lost=false; sample.frame.failsafe=false;
    sample.received_at_us=++test_now;
    assert(filter.update(sample).frame.failsafe);
    sample.frame.channels[config::SBUS_MODE_CHANNEL]=172;
    sample.received_at_us=++test_now;
    assert(!filter.update(sample).frame.failsafe); // good OFF/neutral clears latch
    ControllerInputFilter no_good;
    sample.frame.frame_lost=true;
    assert(no_good.update(sample).received_at_us==0); // loss before first good frame

    const auto mid=config::SBUS_CHANNEL_MID;
    const auto min=config::SBUS_CHANNEL_MIN;
    const auto max=config::SBUS_CHANNEL_MAX;
    ConnectionStopRamp stop;
    stop.start({-10000,5000},1000);
    assert(stop.active());
    auto stopped=stop.update(1000+config::CONNECTION_STOP_DURATION_US/2);
    assert(stopped.left==-5000 && stopped.right==2500);
    stop.start({10000,-10000},1000+config::CONNECTION_STOP_DURATION_US/2);
    assert(stop.update(1000+config::CONNECTION_STOP_DURATION_US).left==0);
    assert(!stop.active()); // repeated loss cannot extend the deadline
    stop.start({10000,-5000},1000);
    stop.reset();
    assert(stop.update(1001).left==0 && !stop.active()); // hard stop wins
    stop.start({10000,10000},1000);
    assert(stop.update(999).left==0 && !stop.active()); // invalid clock is fail-closed
    stop.start({},1000);
    assert(!stop.active());
    ManualRamp ramp;
    const double full = config::MANUAL_MAX_MOTOR_ERPM * config::TWO_PI / 60.0 /
                        (config::POLE_PAIRS * config::GEAR_RATIO);
    auto ramped = ramp.update({full,-full},0.05);
    assert(std::abs(ramped.left_rad_s-full*0.05/config::MANUAL_RAMP_SECONDS)<1e-9);
    assert(ramped.right_rad_s == -ramped.left_rad_s);
    for(int i=0;i<40;++i) ramped=ramp.update({full,-full},0.05);
    assert(std::abs(ramped.left_rad_s-full)<1e-9);
    ramped=ramp.update({-full,full},0.05);
    assert(ramped.left_rad_s>0); // reversal cannot jump sign
    ramped=ramp.update({},0.05);
    assert(ramped.left_rad_s==0 && ramped.right_rad_s==0);
    ramped=ramp.update({full,full},5.0);
    assert(ramped.left_rad_s<=full*0.05/config::MANUAL_RAMP_SECONDS+1e-9);
    ramp.reset();
    WheelVelocities wheels;
    assert(manual_wheel_velocities(mid,mid,wheels));
    assert(wheels.left_rad_s==0 && wheels.right_rad_s==0);
    assert(manual_wheel_velocities(mid+config::SBUS_STEERING_DEADBAND,
                                   mid-config::SBUS_STEERING_DEADBAND,wheels));
    assert(wheels.left_rad_s==0 && wheels.right_rad_s==0);
    // Current transmitter calibration: low raw throttle is physical forward.
    assert(manual_wheel_velocities(min,mid,wheels));
    assert(wheels.left_rad_s>0 && wheels.left_rad_s==wheels.right_rad_s);
    const double limit=wheels.left_rad_s;
    assert(manual_wheel_velocities(max,mid,wheels));
    assert(wheels.left_rad_s<0 && wheels.left_rad_s==wheels.right_rad_s);
    assert(manual_wheel_velocities(mid,max,wheels));
    assert(wheels.left_rad_s==-wheels.right_rad_s);
    assert(wheels.left_rad_s*config::SBUS_STEERING_SIGN>0);
    assert(manual_wheel_velocities(mid,min,wheels));
    assert(wheels.left_rad_s*config::SBUS_STEERING_SIGN<0);
    assert(manual_wheel_velocities(max,max,wheels));
    assert(std::abs(wheels.left_rad_s)<=limit && std::abs(wheels.right_rad_s)<=limit);
    assert(!manual_wheel_velocities(0,mid,wheels));
    assert(wheels.left_rad_s==0 && wheels.right_rad_s==0);
    assert(!manual_wheel_velocities(max,max+1,wheels));
    assert(wheels.left_rad_s==0 && wheels.right_rad_s==0);
    assert(sbus_to_wheel_velocity(mid+config::SBUS_STEERING_DEADBAND+1, config::SBUS_STEERING_DEADBAND)>0);
    // Throttle has a wider neutral band; steering retains its existing response.
    for (const int sign : {-1,1}) {
        const auto boundary=mid+sign*config::SBUS_THROTTLE_DEADBAND;
        assert(manual_wheel_velocities(boundary,mid,wheels));
        assert(wheels.left_rad_s==0 && wheels.right_rad_s==0);
        assert(manual_wheel_velocities(boundary+sign,mid,wheels));
        assert(wheels.left_rad_s*sign<0 && wheels.right_rad_s*sign<0);
    }
    assert(manual_wheel_velocities(mid+config::SBUS_THROTTLE_DEADBAND,mid,wheels));
    assert(wheels.left_rad_s==0 && wheels.right_rad_s==0);
    assert(manual_wheel_velocities(mid,mid+config::SBUS_STEERING_DEADBAND+1,wheels));
    assert(wheels.left_rad_s!=0 && wheels.right_rad_s!=0);
    DriveEnableGate wider_gate;
    rc.frame.channels[config::SBUS_MODE_CHANNEL]=172;
    rc.frame.channels[config::SBUS_THROTTLE_CHANNEL]=mid+config::SBUS_THROTTLE_DEADBAND;
    rc.frame.channels[config::SBUS_STEERING_CHANNEL]=mid;
    rc.received_at_us=test_now;
    wider_gate.update(rc);
    rc.frame.channels[config::SBUS_MODE_CHANNEL]=992;
    assert(wider_gate.update(rc)==DriveMode::MANUAL);
    // Calibrated forward throttle produces the physical motor installation signs.
    assert(manual_wheel_velocities(min,mid,wheels));
    can.sent.clear();
    assert(send_drive(can,wheels.left_rad_s,wheels.right_rad_s,failure));
    assert(value(can.sent[0])<0 && value(can.sent[2])>0);
}
''')
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                    "-Werror", "-Wno-unused-variable", "-I", str(tmp),
                    str(tmp / "drive_control.cpp"), str(tmp / "cubemars_protocol.cpp"),
                    str(root / "src/protocols/nuc_protocol.cpp"),
                    str(tmp / "test.cpp"), "-o", str(tmp / "test")], check=True)
    subprocess.run([str(tmp / "test")], check=True)
    # Compile the actual application entry point against the same host API stubs.
    shutil.copy(root / "src/apps/vehicle_main.cpp", tmp / "main.cpp")
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-I", str(tmp),
                    "-fsyntax-only", str(tmp / "main.cpp")], check=True)
    (tmp / "app_test.cpp").write_text(r'''#include "main.cpp"
#include <cassert>
#include <stdexcept>
#include <vector>
int64_t test_now=1000000;
static unsigned tick=0, scenario=0, feedback_index=0;
static ControllerInput sample;
static std::vector<int32_t> history;
static int32_t decode(const Can::Frame &f) {
 return int32_t((uint32_t(f.data[0])<<24)|(uint32_t(f.data[1])<<16)|
                (uint32_t(f.data[2])<<8)|f.data[3]);
}
static int queue_read(void*q,void*v,unsigned) {
 if(q==rc_input_queue) {
  sample.frame.valid=true;
  sample.frame.channels[config::SBUS_MODE_CHANNEL]=tick==0 || tick==33 ||
    (scenario==1 && tick>=25) ? 172 : scenario==3 ? 1811 : 992;
  sample.frame.channels[config::SBUS_THROTTLE_CHANNEL]=
    tick==0 || tick==33 || scenario==3 || (scenario==1 && tick>=25) ? 992 : 172;
  sample.frame.channels[config::SBUS_STEERING_CHANNEL]=992;
  // Four missing RC updates reach the 200 ms timeout at tick 24.
  if(scenario==3 || tick<=20 || tick>=25)sample.received_at_us=test_now;
  *static_cast<ControllerInput*>(v)=sample;
  return 1;
 }
 if(q==battery_input_queue) {
  BatteryInput b;
  // Combined monitor must not interfere with driving on missing, fresh-faulted,
  // or stale battery observations. Use all states in each control-loop scenario.
  if(tick>=5) {
   b.received_us=tick<10?test_now:1000000;
   b.fresh=tick<10;b.faults=0x100;
   b.sample.pack_voltage_mv=45700;b.sample.charge_pct=49;
   b.sample.cell_voltages_mv.fill(3810);
  }
  *static_cast<BatteryInput*>(v)=b;return 1;
 }
<<<<<<< HEAD
 if(q==nuc_input_queue && scenario==3 && (tick<=20 || tick>=25)) {
  // Arrange command age so the configured NUC timeout occurs at tick 24,
  // matching the RC-loss scenario even when their timeout values differ.
  const int64_t age = tick<=20 ? config::NUC_INPUT_TIMEOUT_US-200000 : 0;
  *static_cast<NucInput*>(v)={500,0,test_now-age};return 1;
=======
 if(q==nuc_input_queue && scenario==3 && (tick<=14 || tick>=25)) {
  *static_cast<NucInput*>(v)={500,0,test_now};return 1;
>>>>>>> c8439b5 (Edit ESP32 to communicate over USB interface instead of UART pins)
 }
 return 0;
}
static int feedback(Can::Frame &f) {
 if(feedback_index==4){feedback_index=0;return ESP_ERR_TIMEOUT;}
 f={};f.id=0x2901+feedback_index++;f.extended=true;f.dlc=8;
 if(scenario==2 && tick>=25) f.data[7]=1;
 return ESP_OK;
}
static void advance() {
 assert(Can::all_sent.size()==4);
 const auto output=decode(Can::all_sent.front());
 history.push_back(output);
 if(tick==24) assert(scenario==3?output>0:output<0); // first stop command retains the last setpoint
 if(tick==26 && scenario==4)assert(output==0); // failed TX cancels ramp
 if(tick==25 && (scenario==1 || scenario==2)) assert(output==0); // OFF/fault abort
 if(tick>=30 && tick<=33) assert(output==0); // deadline and rearm hold
 if(tick==34) {
  if(scenario==0 || scenario==3)
   assert(scenario==3?output>0:output<0); // explicit rearm succeeds
  throw std::runtime_error("done");
 }
 Can::all_sent.clear();++tick;test_now+=50000;
 Can::fail_send=scenario==4 && tick==25;
}
int main() {
 rc_input_queue=reinterpret_cast<void*>(1);
 battery_input_queue=reinterpret_cast<void*>(2);
 nuc_input_queue=reinterpret_cast<void*>(3);
 test_queue_read=queue_read;test_tick=advance;Can::on_receive=feedback;
 for(scenario=0;scenario<5;++scenario) {
  tick=0;feedback_index=0;test_now=1000000;sample={};Can::fail_send=false;
  Can::all_sent.clear();history.clear();
  try {control_task(nullptr);} catch(const std::runtime_error&) {}
  assert(history.size()==35);
  if(scenario==0 || scenario==3) {
   // Restored RC/NUC at tick 25 cannot interrupt deceleration or resume driving.
   if(scenario==3) {
    for(unsigned n=25;n<=30;++n)assert(history[n]<=history[n-1]);
    assert(history[25]>0 && history[29]>0 && history[30]==0);
   } else {
    for(unsigned n=25;n<=30;++n)assert(history[n]>=history[n-1]);
    assert(history[25]<0 && history[29]<0 && history[30]==0);
   }
  }
 }
}
''')
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-I", str(tmp),
                    str(tmp / "drive_control.cpp"), str(tmp / "cubemars_protocol.cpp"),
                    str(root / "src/protocols/nuc_protocol.cpp"),
                    str(root / "src/protocols/bms_interface.cpp"),
                    str(tmp / "app_test.cpp"), "-o", str(tmp / "app_test")], check=True)
    subprocess.run([str(tmp / "app_test")], check=True)
    # Execute the same real control loop with both CAN tasks configured and
    # observation-only policy enabled. Existing motion/stop assertions must hold.
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-I", str(tmp),
                    "-DTERRASCOUT_DRIVE_MONITOR=1",
                    str(tmp / "drive_control.cpp"), str(tmp / "cubemars_protocol.cpp"),
                    str(root / "src/protocols/nuc_protocol.cpp"),
                    str(root / "src/protocols/bms_interface.cpp"),
                    str(tmp / "app_test.cpp"), "-o", str(tmp / "combined_test")], check=True)
    subprocess.run([str(tmp / "combined_test")], check=True)
    transport_test_dir = tmp / "usb_transport"
    transport_test_dir.mkdir()
    (transport_test_dir / "usb_transport_test.cpp").write_text(r'''
#include "usb_serial_jtag.hpp"
#include "driver/usb_serial_jtag.h"
#include <algorithm>
#include <cassert>
#include <cstring>
#include <vector>
static std::vector<uint8_t> input, output;
static size_t input_offset=0;
static int installs=0, uninstalls=0;
int usb_serial_jtag_driver_install(usb_serial_jtag_driver_config_t *config) {
    assert(config->tx_buffer_size>0 && config->rx_buffer_size>64);
    ++installs; return 0;
}
int usb_serial_jtag_driver_uninstall() { ++uninstalls; return 0; }
int usb_serial_jtag_read_bytes(void *buf,uint32_t len,TickType_t) {
    const size_t count=std::min({size_t(len),input.size()-input_offset,size_t(2)});
    std::memcpy(buf,input.data()+input_offset,count);
    input_offset+=count;
    return static_cast<int>(count);
}
int usb_serial_jtag_write_bytes(const void *buf,size_t len,TickType_t) {
    const auto *bytes=static_cast<const uint8_t*>(buf);
    output.assign(bytes,bytes+len);
    return static_cast<int>(len);
}
int main() {
    {
        UsbSerialJtag serial;
        assert(installs==1);
        input={0xA5,1,2,3,4}; input_offset=0;
        uint8_t received[5]{};
        assert(serial.receive_exact(received,sizeof(received),10)==5);
        assert(std::memcmp(received,input.data(),input.size())==0);
        const uint8_t command[]={0xA5,0,1};
        assert(serial.send(command,sizeof(command))==3);
        assert(output==std::vector<uint8_t>(command,command+3));
        input={9,8,7}; input_offset=0;
        assert(serial.receive_exact(received,sizeof(received),10)==3);
    }
    assert(uninstalls==1);
}
''')
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                    "-Werror", "-I", str(root / "include/drivers"), "-I", str(tmp),
                    str(root / "src/drivers/usb_serial_jtag.cpp"),
                    str(transport_test_dir / "usb_transport_test.cpp"),
                    "-o", str(tmp / "usb_transport_test")], check=True)
    subprocess.run([str(tmp / "usb_transport_test")], check=True)
print("Drive host tests passed")
