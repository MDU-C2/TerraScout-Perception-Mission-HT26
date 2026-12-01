#include "cubemars_protocol.hpp"
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>

int main()
{
    const struct {int32_t value; uint8_t bytes[4];} commands[] = {
        {0, {0,0,0,0}}, {200, {0,0,0,0xC8}}, {-200, {0xFF,0xFF,0xFF,0x38}},
        {std::numeric_limits<int32_t>::max(), {0x7F,0xFF,0xFF,0xFF}},
        {std::numeric_limits<int32_t>::min(), {0x80,0,0,0}}
    };
    for (const auto &c : commands) {
        const auto frame = cubemars::encode_erpm(3,c.value);
        assert(frame.id == 0x303 && frame.extended && !frame.rtr && frame.dlc == 4);
        assert(std::memcmp(frame.data,c.bytes,4) == 0);
    }
    assert(cubemars::telemetry_can_id(4) == 0x2904);
    Can::Frame frame{};
    frame.id=0x2903; frame.extended=true; frame.dlc=8;
    // 123.4 degrees, -5000 ERPM, -1.23 A, -20 C, encoder fault.
    const uint8_t bytes[]={0x04,0xD2,0xFE,0x0C,0xFF,0x85,0xEC,0x05};
    std::memcpy(frame.data,bytes,8);
    cubemars::Telemetry telemetry;
    assert(cubemars::decode_telemetry(frame,telemetry));
    assert(telemetry.motor_id==3 && std::abs(telemetry.position_deg-123.4f)<0.001f);
    assert(telemetry.motor_erpm==-5000 && std::abs(telemetry.iq_current_a+1.23f)<0.001f);
    assert(telemetry.driver_temperature_c==-20 && telemetry.error_code==5);
    assert(std::strcmp(cubemars::describe_error(5),"encoder fault")==0);

    for(int kind=0;kind<6;++kind) {
        auto invalid=frame;
        switch(kind) {
            case 0: invalid.extended=false; break;
            case 1: invalid.rtr=true; break;
            case 2: invalid.dlc=7; break;
            case 3: invalid.dlc=9; break;
            case 4: invalid.id=0x2C03; break;
            case 5: invalid.id=0x20002903; break;
        }
        telemetry.motor_erpm=12345;
        assert(!cubemars::decode_telemetry(invalid,telemetry));
        assert(telemetry.motor_erpm==12345); // rejected input cannot overwrite status
    }
    frame.id=0x29FA; // Decoding does not restrict application motor membership.
    frame.data[0]=0x80;frame.data[1]=0;
    frame.data[2]=0x7F;frame.data[3]=0xFF;
    frame.data[4]=0x80;frame.data[5]=0;
    frame.data[6]=0x7F;frame.data[7]=0xFE;
    assert(cubemars::decode_telemetry(frame,telemetry));
    assert(telemetry.motor_id==250 && telemetry.motor_erpm==327670);
    assert(std::abs(telemetry.position_deg+3276.8f)<0.001f);
    assert(std::abs(telemetry.iq_current_a+327.68f)<0.001f);
    assert(telemetry.driver_temperature_c==127 && telemetry.error_code==0xFE);
    assert(std::strcmp(cubemars::describe_error(0xFE),"unknown servo fault code")==0);
}
