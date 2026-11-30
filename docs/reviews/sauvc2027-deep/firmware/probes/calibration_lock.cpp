// Execute the exact production snapshot function and mixer, with only mutex/I/O modeled.
#include <cassert>
#include <cstdio>
#include "config.h"
#include "state_types.h"
#include "comms/params.h"
#include "control/mixer.h"
#include "loop_input_snapshot.inc"
SystemState g_state;
Params g_params{};
int main() {
    g_state.initMutexes();
    g_state.control.armed = true;
    for (int i=0;i<NUM_THRUSTERS;++i) {
        g_params.mot_dir[i] = 1;
        g_state.cal.motor_dir[i] = -1;
    }
    LoopIn input{};
    readInputs(input);
    const int before=input.dir[0];
    const int raw_before=mixer::oneToDshot(0.2f,input.dir[0]);
    g_state.mtx_cal->held=true;
    readInputs(input);
    const int after=input.dir[0];
    const int raw_after=mixer::oneToDshot(0.2f,input.dir[0]);
    assert(before==-1 && after==1 && input.armed);
    assert(raw_before>=48 && raw_before<=1047 && raw_after>=1049 && raw_after<=2047);
    printf("{\"scenario\":\"calibration_mutex_miss\",\"direction_before\":%d,"
           "\"direction_after\":%d,\"dshot_before\":%d,\"dshot_after\":%d,"
           "\"armed_after\":true,\"hardware_measured\":false}\n",
           before,after,raw_before,raw_after);
}
