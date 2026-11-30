#!/usr/bin/env python3
"""Execute upstream IDF4.4.7 rmt_write_items with an explicitly modeled TX semaphore.

Input is the official components/driver/rmt.c source. No peripheral is opened.
This establishes which wait is requested, not real ISR/physical timing.
"""
from pathlib import Path
import argparse
import hashlib
import json
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("source", type=Path)
args = parser.parse_args()
source = args.source.read_text()
begin = source.index("esp_err_t rmt_write_items(")
end = source.index("esp_err_t rmt_wait_tx_done(", begin)
function = source[begin:end]
prefix = r'''
#include <cassert>
#include <cstdio>
#include <cstdint>
#include <stdexcept>
using esp_err_t = int;
using rmt_channel_t = int;
using rmt_idle_level_t = unsigned;
struct rmt_item32_t { unsigned level0, duration0, level1, duration1; };
struct rmt_obj_t {
  void* tx_sem; const rmt_item32_t* tx_data; int tx_len_rem,tx_offset,tx_sub_len;
  bool wait_done;
};
static rmt_obj_t object{};
static rmt_obj_t* p_rmt_obj[8]{&object};
static struct { struct {void* regs; void* mem;} hal; } rmt_contex;
#define ESP_RETURN_ON_FALSE(condition,error,...) do { if (!(condition)) return error; } while (0)
#define RMT_IS_TX_CHANNEL(channel) ((channel)>=0 && (channel)<8)
#define ESP_ERR_INVALID_ARG -1
#define ESP_FAIL -2
#define ESP_OK 0
#define RMT_MEM_ITEM_NUM 64
#define portMAX_DELAY UINT32_MAX
static bool semaphore_ready;
static uint32_t requested_wait;
static unsigned take_count;
int xSemaphoreTake(void*, uint32_t wait) {
  requested_wait=wait; ++take_count;
  if (!semaphore_ready) throw std::runtime_error("modeled TX semaphore unavailable");
  semaphore_ready=false; return 1;
}
void xSemaphoreGive(void*) { semaphore_ready=true; }
int rmt_ll_tx_get_mem_blocks(void*,int) { return 1; }
rmt_idle_level_t rmt_ll_tx_get_idle_level(void*,int) { return 0; }
bool rmt_ll_is_tx_loop_enabled(void*,int) { return false; }
void rmt_fill_memory(int,const rmt_item32_t*,int,int) {}
void rmt_set_tx_loop_mode(int,bool) {}
void rmt_set_tx_thr_intr_en(int,int,int) {}
void rmt_ll_write_memory(void*,int,const rmt_item32_t*,int,int) {}
void rmt_tx_start(int,bool) {}
'''
suffix = r'''
int main() {
  rmt_item32_t frame[16]{};
  semaphore_ready=true;
  assert(rmt_write_items(0,frame,16,false)==ESP_OK);
  assert(take_count==1 && requested_wait==portMAX_DELAY);
  // TX-end interrupt has not released the semaphore for the preceding frame.
  bool caught=false;
  try { (void)rmt_write_items(0,frame,16,false); }
  catch (const std::runtime_error&) { caught=true; }
  assert(caught && take_count==2 && requested_wait==portMAX_DELAY);
  printf("{\"wait_tx_done\":false,\"prior_tx_unfinished\":true,"
         "\"requested_semaphore_wait_ticks\":%u,\"blocking_request_observed\":true,"
         "\"hardware_measured\":false}\n",requested_wait);
}
'''
with tempfile.TemporaryDirectory(prefix="idf-rmt-wait-") as directory:
    temporary = Path(directory)
    (temporary / "probe.cpp").write_text(prefix + function + suffix)
    subprocess.run(["g++", "-std=gnu++17", "-O0", str(temporary / "probe.cpp"),
                    "-o", str(temporary / "probe")], check=True)
    result = json.loads(subprocess.check_output([str(temporary / "probe")], text=True))
result.update(source_sha256=hashlib.sha256(args.source.read_bytes()).hexdigest(),
              function_sha256=hashlib.sha256(function.encode()).hexdigest(),
              source_url="https://github.com/espressif/esp-idf/blob/v4.4.7/components/driver/rmt.c")
print(json.dumps(result, indent=2))
