"""Check real RM2027 cache/USB layouts and production receive/send functions.

Run with --cc native-gcc --arm-cc arm-none-eabi-gcc. Native execution uses
captured USB writes and a fixed clock; ARM compile checks target struct layout.
The unrelated remote-control receive type is stubbed. This does not exercise
USB DMA scheduling, malformed/fragmented referee input or physical hardware.
"""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
MASTER = ROOT / "modules/master_machine"
REFEREE = ROOT / "modules/referee"
source = (MASTER / "master_process.c").read_text(encoding="utf-8")
ref_source = (REFEREE / "rm_referee.c").read_text(encoding="utf-8")
ref_header = (REFEREE / "rm_referee.h").read_text(encoding="utf-8")


def function(text, name):
    match = re.search(r"(?:static\s+)?void\s+" + name + r"\([^)]*\)\s*\{", text)
    assert match, name
    depth = 1
    for end in range(match.end(), len(text)):
        depth += (text[end] == "{") - (text[end] == "}")
        if depth == 0:
            return text[match.start():end + 1]
    raise AssertionError(name)


def uncomment(text):
    return re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)


cache_types = ref_header[ref_header.index("#pragma pack(1)"):
                         ref_header.index("} referee_info_t;") + len("} referee_info_t;")]
declarations = "\n".join(re.findall(r"^static SendData\w+_s\s+\w+;", source, re.M))
init_start = source.index("Vision_Recv_s *VisionInit(", source.index("#ifdef VISION_USE_VCP"))
init_end = source.index("return &recv_data;", init_start)
header_initializers = re.findall(
    r"SEND_\w+\.frame_header\.sof\s*=\s*SEND_SOF;.*?append_CRC8_check_sum\s*\(.*?;",
    uncomment(source[init_start:init_end]), re.S)
assert len(header_initializers) == 14, "Unexpected upload header initialization"

checks = r'''
#include <stddef.h>
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "usb_typdef.h"
#include "referee_protocol.h"
#define SIZE(type, n) _Static_assert(sizeof(type) == (n), #type " size")
#define OFF(type, field, n) _Static_assert(offsetof(type, field) == (n), #type "." #field)
#define PACKET(type, n) SIZE(type, n); OFF(type, time_stamp, 4); OFF(type, data, 8); OFF(type, crc, (n)-2)
SIZE(FrameHeader_t, 4);
PACKET(SendDataImu_s, 34);
PACKET(SendDataGameStatus_s, 13);
PACKET(SendDataRfidStatus_s, 16);
PACKET(SendDataRobotStatus_s, 39);
PACKET(SendDataAllRobotHp_s, 26);
PACKET(SendDataGroundRobotPosition_s, 58);
PACKET(SendDataBuff_s, 17);
PACKET(SendDataEvent_s, 12);
PACKET(SendDataSentryInfo_s, 18);
OFF(SendDataRfidStatus_s, data.rfid_status_2, 12);
OFF(SendDataRobotStatus_s, data.robot_pos_x, 20);
OFF(SendDataRobotStatus_s, data.projectile_allowance_17mm, 33);
OFF(SendDataRobotStatus_s, data.remaining_gold_coin, 35);
OFF(SendDataAllRobotHp_s, data.ally_outpost_HP, 20);
OFF(SendDataGroundRobotPosition_s, data.engineer_x, 16);
OFF(SendDataGroundRobotPosition_s, data.standard_3_x, 24);
OFF(SendDataGroundRobotPosition_s, data.standard_4_x, 32);
OFF(SendDataGroundRobotPosition_s, data.standard_5_x, 40);
OFF(SendDataGroundRobotPosition_s, data.reserved1, 48);
OFF(SendDataBuff_s, data.cooling_buff, 9);
OFF(SendDataBuff_s, data.defence_buff, 11);
OFF(SendDataBuff_s, data.vulnerability_buff, 12);
OFF(SendDataBuff_s, data.attack_buff, 13);
SIZE(ext_game_robot_HP_t, 24);
SIZE(ext_event_data_t, 8);
SIZE(ext_game_robot_state_t, 17);
SIZE(ext_game_robot_pos_t, 12);
SIZE(ext_buff_musk_t, 7);
SIZE(ext_robot_hurt_t, 7);
SIZE(rfid_status_t, 6);
SIZE(ground_robot_position_t, 40);
SIZE(sentry_info_t, 14);
OFF(ext_game_robot_state_t, bullet_speed_limit, 12);
OFF(ext_robot_hurt_t, hit_sequence, 1);
OFF(ext_robot_hurt_t, hit_position_x, 3);
OFF(ext_game_robot_HP_t, outpost_R_HP, 12);
OFF(ext_game_robot_HP_t, outpost_B_HP, 16);
'''
test = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "CRC8_CRC16.h"
#include "crc_ref.h"
'''
test += cache_types + "\n#pragma pack()\n" + declarations
test += r'''
static referee_info_t referee_info;
static referee_info_t *refer_data = &referee_info;
static struct { float yaw, pitch, roll, yaw_vel, pitch_vel, roll_vel; } send_data;
static uint8_t stream[1024];
static size_t stream_len;
static float DWT_GetTimeline_ms(void) { return 123456.0f; }
static void USBTransmit(uint8_t *data, uint16_t len)
{
    assert(stream_len + len <= sizeof(stream));
    memcpy(stream + stream_len, data, len);
    stream_len += len;
}
'''
test += "\nstatic void init_headers(void) {\n" + "\n".join(header_initializers) + "\n}\n"
test += function(ref_source, "JudgeReadData")
senders = ["Imu", "GameStatus", "RfidStatus", "RobotStatus", "AllRobotHp",
           "GroundRobotPosition", "Buff", "Event", "SentryInfo"]
test += "\n".join(function(source, "UsbSend" + name + "Data") for name in senders)
test += function(source, "UsbSendData")
test += r'''
static uint16_t u16(const uint8_t *p) { return p[0] | ((uint16_t)p[1] << 8); }
static void put16(uint8_t *p, uint16_t x) { p[0] = x; p[1] = x >> 8; }
static float f32(const uint8_t *p) { float x; memcpy(&x, p, 4); return x; }
static void load_referee(uint16_t id, const uint8_t *data, uint16_t n)
{
    uint8_t frame[128] = {0};
    assert(n + 10U <= sizeof(frame));
    frame[0] = 0xa5;
    put16(frame+1, n);
    Append_CRC8_Check_Sum(frame, 5);
    put16(frame+5, id);
    memcpy(frame+7, data, n);
    Append_CRC16_Check_Sum(frame, n+9);
    JudgeReadData(frame);
}
static void packet(uint8_t id, size_t n)
{
    assert(stream_len == n && stream[0] == 0x5a);
    assert(stream[1] == n-6 && stream[2] == id);
    assert(verify_CRC8_check_sum(stream, 4));
    assert(verify_CRC16_check_sum(stream, n));
    assert(stream[4] == 0x40 && stream[5] == 0xe2 && stream[6] == 1 && stream[7] == 0);
}
int main(void)
{
    init_headers();
    // Wire lengths used by the real parser must match every cache destination.
    #define CACHE(member, length) assert(sizeof(referee_info.member) == (length))
    CACHE(GameState, LEN_game_state); CACHE(GameResult, LEN_game_result);
    CACHE(GameRobotHP, LEN_game_robot_HP); CACHE(EventData, LEN_event_data);
    CACHE(GameRobotState, LEN_game_robot_state); CACHE(PowerHeatData, LEN_power_heat_data);
    CACHE(GameRobotPos, LEN_game_robot_pos); CACHE(BuffMusk, LEN_buff_musk);
    CACHE(RobotHurt, LEN_robot_hurt); CACHE(ShootData, LEN_shoot_data);
    CACHE(RFIDStatus, LEN_RFID_status); CACHE(GroundRobotPos, LEN_ground_robot_pos);
    CACHE(ProjectileAllowance, LEN_projectile_allowance); CACHE(SentryInfo, LEN_sentry_decision);
    // Each RFID bit survives raw referee input -> cache -> actual USB packet.
    for (unsigned bit=0; bit<48; ++bit) {
        uint8_t raw[6] = {0};
        raw[bit/8] = 1U << (bit%8);
        load_referee(0x0209, raw, sizeof(raw));
        stream_len=0; UsbSendRfidStatusData(); packet(0x0a, 16);
        assert(memcmp(stream+8, raw, 6) == 0);
    }
    // New state flag byte is after the float speed limit, not inside it.
    uint8_t state[17] = {7, 3};
    put16(state+2, 450); put16(state+4, 600);
    put16(state+6, 80); put16(state+8, 300); put16(state+10, 100);
    float speed_limit=30.0f; memcpy(state+12, &speed_limit, 4); state[16]=5;
    load_referee(0x0201, state, sizeof(state));
    assert(refer_data->GameRobotState.bullet_speed_limit == 30.0f);
    assert(refer_data->GameRobotState.power_management_gimbal_output == 1);
    assert(refer_data->GameRobotState.power_management_chassis_output == 0);
    assert(refer_data->GameRobotState.power_management_shooter_output == 1);
    uint8_t hurt[7] = {0x52, 0x34, 0x12, 0xff, 0xff, 2, 0};
    load_referee(0x0206, hurt, sizeof(hurt));
    assert(refer_data->RobotHurt.hit_sequence == 0x1234);
    assert(refer_data->RobotHurt.hit_position_x == -1);
    // Regression: 12-byte position must not overwrite the following buff cache.
    uint8_t buff[7] = {10, 0x2c, 1, 20, 30, 0x34, 0x12};
    load_referee(0x0204, buff, sizeof(buff));
    float pos[3] = {1.25f, -2.5f, 90.0f};
    load_referee(0x0203, (uint8_t *)pos, sizeof(pos));
    assert(memcmp(&refer_data->BuffMusk, buff, 7) == 0);
    uint8_t heat[14] = {0}; put16(heat+10, 77);
    load_referee(0x0202, heat, sizeof(heat));
    uint8_t ammo[8] = {0}; put16(ammo, 400); put16(ammo+4, 1234);
    load_referee(0x0208, ammo, sizeof(ammo));
    stream_len=0; UsbSendRobotStatusData(); packet(0x0b, 39);
    assert(stream[8]==7 && stream[9]==3 && u16(stream+10)==450 && u16(stream+12)==600);
    assert(u16(stream+14)==80 && u16(stream+16)==300 && u16(stream+18)==77);
    assert(f32(stream+20)==1.25f && f32(stream+24)==-2.5f && f32(stream+28)==90.0f);
    assert(stream[32] == 0x52 && u16(stream+33)==400 && u16(stream+35)==1234);
    stream_len=0; UsbSendBuffData(); packet(0x0d, 17);
    assert(memcmp(stream+8, buff, 7) == 0); // cooling=300, attack offset=5.
    uint8_t hp[24];
    for (unsigned i=0; i<12; ++i) put16(hp+2*i, 100+i);
    load_referee(0x0003, hp, sizeof(hp));
    const unsigned identities[] = {7, 107, 0, 1, 101};
    for (unsigned i=0; i<5; ++i) {
        refer_data->GameRobotState.robot_id=identities[i];
        stream_len=0; UsbSendAllRobotHpData(); packet(0x06, 26);
        const uint16_t expected[8] = {100,0,102,103,0,105,i==0?106:i==1?108:0,107};
        for (unsigned j=0; j<8; ++j) assert(u16(stream+8+2*j)==expected[j]);
    }
    float ground[10] = {1,2,99,98,3,4,5,6,97,96};
    load_referee(0x020b, (uint8_t *)ground, sizeof(ground));
    memset(&SEND_GROUND_ROBOT_POSITION_DATA.data, 0xff, 48);
    stream_len=0; UsbSendGroundRobotPositionData(); packet(0x09, 58);
    const float expected_pos[12] = {1,2,0,0,3,4,5,6,0,0,0,0};
    for (unsigned i=0; i<12; ++i) assert(f32(stream+8+4*i)==expected_pos[i]);
    // Receive new event/sentry cache sizes without changing the disabled USB layouts.
    uint8_t event[8] = {1,2,3,4,5,6,7,8};
    load_referee(0x0101, event, sizeof(event));
    assert(memcmp(&refer_data->EventData, event, 8)==0);
    uint8_t sentry[14]; for (unsigned i=0; i<14; ++i) sentry[i]=i+1;
    load_referee(0x020d, sentry, sizeof(sentry));
    assert(memcmp(&refer_data->SentryInfo, sentry, 14)==0);
    stream_len=0; UsbSendEventData(); packet(0x04, 12);
    stream_len=0; UsbSendSentryInfoData(); packet(0x0e, 18);
    assert(memcmp(stream+8, sentry, 6)==0);
    // Real scheduler still emits only 02,07,0A,0B with valid consecutive boundaries.
    send_data.yaw=1.0f; send_data.pitch=-2.0f; send_data.roll=3.0f;
    send_data.yaw_vel=4.0f; send_data.pitch_vel=5.0f; send_data.roll_vel=6.0f;
    refer_data->GameState.game_progress=4; refer_data->GameState.stage_remain_time=123;
    stream_len=0; UsbSendData();
    const uint8_t ids[] = {0x02,0x07,0x0a,0x0b};
    const size_t sizes[] = {34,13,16,39};
    size_t offset=0;
    for (unsigned i=0; i<4; ++i) {
        assert(stream[offset]==0x5a && stream[offset+2]==ids[i]);
        assert(stream[offset+1]+6U==sizes[i]);
        assert(verify_CRC8_check_sum(stream+offset, 4));
        assert(verify_CRC16_check_sum(stream+offset, sizes[i]));
        offset+=sizes[i];
    }
    assert(offset==stream_len);
    const float imu[6] = {1,-2,3,4,5,6};
    assert(memcmp(stream+8, imu, sizeof(imu))==0);
    assert(stream[42]==4 && u16(stream+43)==123);
    puts("PASS RM2027 referee-to-USB mapping, 48 RFID bits, 16-bit buff, red/blue HP, zero slots, layouts, CRC and active packet sequence");
    return 0;
}
'''

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--cc", required=True)
parser.add_argument("--arm-cc", required=True)
args = parser.parse_args()
with tempfile.TemporaryDirectory(prefix="rm2027_upload_") as temp:
    path = Path(temp)
    (path / "remote_control.h").write_text("#include <stdint.h>\ntypedef struct { uint8_t unused; } RC_ctrl_t;\n")
    # Windows production CRC include differs only in case; allow POSIX hosts too.
    (path / "crc8_crc16.h").write_bytes((MASTER / "CRC8_CRC16.h").read_bytes())
    (path / "main.h").write_text("#include <stdint.h>\n")
    includes = ["-I" + str(p) for p in (path, MASTER, REFEREE)]
    layout_file = path / "layout.c"
    layout_file.write_text(checks, encoding="utf-8")
    subprocess.run([args.arm_cc, "-std=c11", "-mcpu=cortex-m4", "-mthumb", *includes,
                    "-c", str(layout_file), "-o", str(path / "layout.o")], check=True)
    print("PASS ARM Cortex-M4 sizeof/offsetof checks", flush=True)
    test_file = path / "test.c"
    test_file.write_text(checks + test, encoding="utf-8")
    subprocess.run([args.cc, "-std=c11", "-Wall", "-Wextra", "-Werror", *includes,
                    str(test_file), str(MASTER / "CRC8_CRC16.c"), str(REFEREE / "crc_ref.c"),
                    "-o", str(path / "test.exe")], check=True)
    subprocess.run([str(path / "test.exe")], check=True)
