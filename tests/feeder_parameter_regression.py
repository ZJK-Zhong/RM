"""Check the production loader config and active load branches with native C stubs.

Does not flash hardware. Optional --reference-config compares the standalone
feeder speed, proportional gain and current limit with this application's values.
"""
from pathlib import Path
import argparse
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('--cc', default='gcc')
parser.add_argument('--reference-config', type=Path)
args = parser.parse_args()
source = (root / 'application/shoot/shoot.c').read_text(encoding='utf-8')
definitions = (root / 'application/robot_def.h').read_text(encoding='utf-8')


def block_at(marker):
    start = source.index(marker)
    opening = source.index('{', start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


names = ['FEEDER_ROTOR_SPEED_DEG_S', 'FEEDER_SPEED_KP', 'FEEDER_CURRENT_LIMIT_A']
macros = '\n'.join(re.search(r'^#define\s+' + name + r'\s+[^\n]+', definitions, re.M).group(0)
                   for name in names)
reference_checks = ''
if args.reference_config:
    reference = args.reference_config.read_text(encoding='utf-8')
    for name in names:
        value = re.search(r'^#define\s+' + name + r'\s+([\d.]+)f', reference, re.M).group(1)
        reference_checks += f'assert({name} == {value}f);\n'

max_current = re.search(r'^#define\s+MAX_CURRENT\s+[^\n]+', source, re.M).group(0)
config = block_at('Motor_Init_Config_s loader_config =') + ';'
branches = block_at('if(shoot_cmd_recv.load_mode==LOAD_STOP)') + '\n'
branches += block_at('if(shoot_cmd_recv.load_mode==LOAD_BURSTFIRE)')
code = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
enum { MOTOR_FEED, SPEED_LOOP, MOTOR_DIRECTION_NORMAL, M2006, PID_Integral_Limit,
       LOAD_STOP, LOAD_BURSTFIRE };
typedef struct { float Kp, Ki, Kd, MaxOut, IntegralLimit; unsigned Improve; } PID_Config;
typedef struct {
    struct { void *can_handle; unsigned tx_id; } can_init_config;
    struct { PID_Config angle_PID, speed_PID, current_PID; } controller_param_init_config;
    struct { unsigned angle_feedback_source, speed_feedback_source, outer_loop_type,
                      close_loop_type, motor_reverse_flag; } controller_setting_init_config;
    unsigned motor_type;
} Motor_Init_Config_s;
static int hcan2;
static struct { struct { float real_current; } measure; float reference; unsigned enabled; } motor;
static typeof(motor) *loader = &motor;
static struct { unsigned load_mode; } shoot_cmd_recv;
static void DJIMotorEnable(typeof(motor) *m) { m->enabled = 1; }
static void DJIMotorStop(typeof(motor) *m) { m->enabled = 0; }
static void DJIMotorSetRef(typeof(motor) *m, float ref) { m->reference = ref; }
'''
code += macros + '\n' + max_current + '\n'
code += 'static void RunLoad(unsigned mode) { shoot_cmd_recv.load_mode = mode;\n' + branches + '\n}\n'
code += 'int main(void) {\n' + config + '\n' + reference_checks
code += r'''
    PID_Config speed = loader_config.controller_param_init_config.speed_PID;
    assert(speed.Kp == FEEDER_SPEED_KP && speed.Ki == 0 && speed.Kd == 0);
    assert(speed.MaxOut == 10000 && speed.MaxOut == FEEDER_CURRENT_LIMIT_A * 1000);
    assert(loader_config.can_init_config.can_handle == &hcan2);
    assert(loader_config.can_init_config.tx_id == 1);
    assert(loader_config.motor_type == M2006);
    assert(loader_config.controller_setting_init_config.close_loop_type == SPEED_LOOP);
    motor.measure.real_current = 0;
    RunLoad(LOAD_BURSTFIRE);
    assert(motor.enabled && motor.reference == FEEDER_ROTOR_SPEED_DEG_S);
    motor.measure.real_current = MAX_CURRENT + 1;
    RunLoad(LOAD_BURSTFIRE);
    assert(motor.enabled && motor.reference == -FEEDER_ROTOR_SPEED_DEG_S);
    RunLoad(LOAD_STOP);
    assert(!motor.enabled);
    printf("PASS loader: target=%.1f deg/s, Kp=%.1f, limit=%.0f (%.0f A), CAN2/ID1, reverse and stop\n",
           FEEDER_ROTOR_SPEED_DEG_S, speed.Kp, speed.MaxOut, FEEDER_CURRENT_LIMIT_A);
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='feeder-parameters-') as temp:
    folder = Path(temp)
    (folder / 'test.c').write_text(code, encoding='utf-8')
    subprocess.run([args.cc, '-std=gnu11', '-Wall', '-Wextra', '-Werror', str(folder / 'test.c'),
                    '-o', str(folder / 'test.exe')], check=True)
    subprocess.run([str(folder / 'test.exe')], check=True)
