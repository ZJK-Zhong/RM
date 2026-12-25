"""Run ShootTask and the production PID to check braking and mode transitions.

Hardware, messaging and motor enable/reference calls are stubbed. Does not
simulate wheel inertia or measure real stopping time and never flashes hardware.
"""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
shoot = (root / 'application/shoot/shoot.c').read_text(encoding='utf-8')
cmd = (root / 'application/cmd/robot_cmd.c').read_text(encoding='utf-8')
controller = (root / 'modules/algorithm/controller.c').read_text(encoding='utf-8')
header = (root / 'modules/algorithm/controller.h').read_text(encoding='utf-8')


def block(text, marker):
    start = text.index(marker)
    opening = text.index('{', start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]


code = r'''
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
static float DWT_GetDeltaT(uint32_t *count) { ++*count; return .001f; }
'''
code += header[header.index('typedef enum'):header.rindex('#endif')]
for marker in ['static void f_Integral_Limit(', 'static void f_Output_Limit(',
               'void PIDReset(', 'void PIDInit(', 'float PIDCalculate(']:
    code += block(controller, marker) + chr(10)

code += r'''
enum { SHOOT_OFF, SHOOT_ON, SHOOT_ZERO_FORCE, FRICTION_OFF, FRICTION_ON,
       LOAD_STOP, LOAD_BURSTFIRE, MOTOR_FEED, SPEED_LOOP, MOTOR_DIRECTION_NORMAL,
       M3508, GIMBAL_GYRO_MODE, CHASSIS_ZERO_FORCE };
typedef struct {
    struct { void *can_handle; unsigned tx_id; } can_init_config;
    struct { PID_Init_Config_s angle_PID, speed_PID, current_PID; } controller_param_init_config;
    struct { unsigned angle_feedback_source, speed_feedback_source, outer_loop_type,
                      close_loop_type, motor_reverse_flag; } controller_setting_init_config;
    unsigned motor_type;
} Motor_Init_Config_s;
static int hcan1;
typedef struct { struct { float speed_aps, real_current; } measure;
                 float reference; unsigned enabled; PIDInstance pid; } Motor;
static Motor left, right, feeder;
static Motor *friction_l=&left, *friction_r=&right, *loader=&feeder;
static struct { unsigned shoot_mode, friction_mode, load_mode; } next_cmd, shoot_cmd_recv, shoot_cmd_send;
static struct { unsigned gimbal_mode; } gimbal_cmd_send;
static struct { unsigned chassis_mode; } chassis_cmd_send;
static int shoot_sub, shoot_pub, shoot_feedback_data;
static float target, ref, erro;
static void DJIMotorEnable(Motor *m) { m->enabled=1; }
static void DJIMotorStop(Motor *m) { m->enabled=0; }
static void DJIMotorSetRef(Motor *m, float ref) { m->reference=ref; }
static void SubGetMessage(int sub, typeof(next_cmd) *out) { (void)sub; *out=next_cmd; }
static void PubPushMessage(int pub, int *data) { (void)pub; (void)data; }
static void UpdateRCGimbalInput(void) {}
'''
definitions = (root / 'application/robot_def.h').read_text(encoding='utf-8')
code += chr(10).join(line for line in definitions.splitlines() if line.startswith('#define FEEDER_'))
code += chr(10) + next(line for line in shoot.splitlines() if line.startswith('#define MAX_CURRENT'))
code += chr(10) + block(shoot, 'void ShootTask()')
code += chr(10) + block(cmd, 'static void RunGimbalRCMode(void)')
code += chr(10) + 'int main(void) {' + chr(10)
code += block(shoot, 'Motor_Init_Config_s friction_config =') + ';' + chr(10)
code += r'''
    PIDInit(&left.pid, &friction_config.controller_param_init_config.speed_PID);
    PIDInit(&right.pid, &friction_config.controller_param_init_config.speed_PID);
    for (unsigned stop_path=0; stop_path<3; ++stop_path) {
        next_cmd=(typeof(next_cmd)){.shoot_mode=SHOOT_ON, .friction_mode=FRICTION_ON,
                                   .load_mode=LOAD_BURSTFIRE};
        ShootTask();
        assert(left.enabled && right.enabled && feeder.enabled);
        assert(left.reference>0 && right.reference==left.reference);
        left.measure.speed_aps=-36000;
        right.measure.speed_aps=36000;
        if (stop_path==0) {
            next_cmd.friction_mode=FRICTION_OFF; next_cmd.load_mode=LOAD_STOP;
        } else if (stop_path==1) {
            next_cmd.shoot_mode=SHOOT_OFF;
        } else {
            RunGimbalRCMode(); next_cmd=shoot_cmd_send;
        }
        ShootTask();
        assert(left.enabled && right.enabled && !feeder.enabled);
        assert(left.reference==0 && right.reference==0);
        // Actual PID must produce current opposite to each wheel's signed speed.
        float il=PIDCalculate(&left.pid,left.measure.speed_aps,-left.reference);
        float ir=PIDCalculate(&right.pid,right.measure.speed_aps,right.reference);
        assert(il>0 && ir<0);
        assert(fabsf(il)<=left.pid.MaxOut && fabsf(ir)<=right.pid.MaxOut);
        ShootTask();
        assert(left.enabled && right.enabled && left.reference==0 && right.reference==0);
        assert(PIDCalculate(&left.pid,0,-left.reference)==0);
        assert(PIDCalculate(&right.pid,0,right.reference)==0);
        next_cmd=(typeof(next_cmd)){.shoot_mode=SHOOT_ON, .friction_mode=FRICTION_ON,
                                   .load_mode=LOAD_STOP};
        ShootTask();
        assert(left.enabled && right.enabled && left.reference>0 && right.reference>0);
        next_cmd.shoot_mode=SHOOT_ZERO_FORCE;
        ShootTask();
        assert(!left.enabled && !right.enabled && !feeder.enabled);
        assert(left.reference==0 && right.reference==0 && feeder.reference==0);
    }
    puts("PASS friction braking: off/mode change/gimbal_rc, signed bounded PID current, restart and zero-force");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='friction-braking-') as temp:
    path = Path(temp) / 'test.c'
    path.write_text(code, encoding='utf-8')
    exe = path.with_suffix('.exe')
    subprocess.run(['gcc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', str(path),
                    '-o', str(exe), '-lm'], check=True)
    subprocess.run([str(exe)], check=True)
