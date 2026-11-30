// Offline evidence probe. Includes the actual unmodified output-task source.
// I/O and the RTOS clock are modeled; no MCU timing or physical output is claimed.
#include <cassert>
#include <cstdio>
#include <stdexcept>
#include <string>
#include "tasks/task_dshot_rmt.cpp"

SystemState g_state;
Params g_params{};
volatile uint32_t g_stack_hw[6]{};
volatile bool g_thr_beep_req = false;
static bool mutex_loss;
static unsigned sent, armed_nonzero, after_disarm;
static uint32_t first_ms, last_ms, max_gap;
static bool last_armed;
static int last_demand;

TickType_t xTaskGetTickCount() { return host_millis; }
void vTaskDelay(TickType_t n) { host_millis += n; }
UBaseType_t uxTaskGetStackHighWaterMark(void*) { return 4096; }
void vTaskDelayUntil(TickType_t* previous, TickType_t n) {
    *previous += n;
    host_millis = *previous;
    // The authoritative arm state changes but the control producer has stopped.
    if (host_millis >= 250) g_state.control.armed = false;
    // Simulate permanent contention after a valid initial snapshot.
    if (mutex_loss) g_state.mtx_thrusters->held = true;
    if (host_millis > 5000) throw std::runtime_error("end deterministic run");
}
namespace thruster_link {
void begin() {}
void send(const int16_t cmd[NUM_THRUSTERS], bool armed, bool estop, bool rpm, bool) {
    assert(!estop); assert(!rpm);
    if (sent == 0) first_ms = host_millis;
    else if (host_millis-last_ms > max_gap) max_gap = host_millis-last_ms;
    ++sent; last_ms=host_millis; last_armed=armed; last_demand=cmd[0];
    if (armed && cmd[0] != 0) {
        ++armed_nonzero;
        if (!g_state.control.armed) ++after_disarm;
    }
}
bool poll(int16_t*,uint8_t*,uint8_t&) { return false; }
bool linkOk() { return true; }
uint32_t picoUptime() { return host_millis; }
bool bytesRecent() { return true; }
void resyncRx() {}
uint32_t flapCount() { return 0; }
void sendConfig(float,float,float,float,float,float,float,uint8_t,uint8_t,float,float) {}
}
namespace thrust_trim {
void reset() {}
void update(const float*,const int16_t*,uint8_t,float,bool) {}
}
namespace ui_log { void set(const char*) {} }
namespace mav_stream { void queueStatusText(uint8_t,const char*) {} }

int main(int argc,char** argv) {
    mutex_loss = argc > 1 && std::string(argv[1]) == "mutex_loss";
    g_state.initMutexes();
    g_state.control.armed = true;
    g_state.thrusters.armed = true;
    for (int i=0;i<NUM_THRUSTERS;++i) {
        g_state.thrusters.throttle[i] = 600;
        g_state.thrusters.norm[i] = 0.25f;
    }
    try { Task_DShot_RMT(nullptr); } catch (const std::runtime_error&) {}
    // This assertion verifies reproduction of the defect, not a safe behavior.
    assert(sent == 2501 && armed_nonzero == sent && after_disarm > 0);
    assert(last_ms == 5000 && last_armed && last_demand == 600 && max_gap == 2);
    printf("{\"scenario\":\"%s\",\"frames\":%u,\"armed_nonzero_frames\":%u,"
           "\"frames_after_control_disarm\":%u,\"first_simulated_ms\":%u,"
           "\"last_simulated_ms\":%u,\"maximum_simulated_gap_ms\":%u,"
           "\"last_armed\":true,\"last_dshot\":%d,\"hardware_measured\":false}\n",
           mutex_loss ? "mutex_loss" : "control_producer_frozen", sent,
           armed_nonzero,after_disarm,first_ms,last_ms,max_gap,last_demand);
}
