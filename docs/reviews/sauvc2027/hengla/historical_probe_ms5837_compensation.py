from pathlib import Path
import subprocess, tempfile, sys, json
ROOT = Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory(prefix='ms5837_audit_') as d:
 p=Path(d)
 (p/'Arduino.h').write_text(r"""#pragma once
#include <cstdint>
#include <cmath>
#include <cstddef>
#include <algorithm>
#define F(x) x
inline uint32_t audit_clock = 0;
inline uint32_t millis() { return ++audit_clock; }
inline void delay(uint32_t n) { audit_clock += n; }
inline void yield() {}
inline int constrain(int x,int lo,int hi) { return std::max(lo,std::min(hi,x)); }
""")
 (p/'Wire.h').write_text(r"""#pragma once
#include <cstdint>
class TwoWire { public:
 uint32_t d1=0,d2=0,value=0; int shift=0,stage=0;
 void beginTransmission(uint8_t) {}
 void write(uint8_t c) { if((c&0xf0)==0x40) stage=1; if((c&0xf0)==0x50) stage=2; }
 int endTransmission() { return 0; }
 uint8_t requestFrom(uint8_t,uint8_t n) { value=stage==1?d1:d2; shift=16; return n; }
 int read() { int v=(value>>shift)&255; shift-=8; return v; }
};
inline TwoWire Wire;
""")
 (p/'probe.cpp').write_text(r"""#include "MS5837.h"
#include <iostream>
#include <iomanip>
static const double k[7]={0,34982,36352,20328,22354,26646,26146};
struct Probe:MS5837 { Probe(TwoWire* w):MS5837(w) {
 _type=MS5837_TYPE_30;
 C[0]=0; C[1]=k[1]*32768; C[2]=k[2]*65536;
 C[3]=k[3]/256; C[4]=k[4]/128; C[5]=k[5]*256;
 C[6]=k[6]/8388608; C[7]=1.0/8192;
} };
struct Terms {double temp,off,sens,ti,offi,sensi;};
Terms terms(uint32_t d2) {
 double dt=d2-k[5]*256, t=2000+dt*k[6]/8388608;
 Terms x{t,k[2]*65536+k[4]*dt/128,k[1]*32768+k[3]*dt/256,0,0,0};
 if(t<2000) {x.ti=3*dt*dt/8589934592; x.offi=1.5*(t-2000)*(t-2000); x.sensi=.625*(t-2000)*(t-2000);
   if(t < -1500){x.offi+=7*(t+1500)*(t+1500);x.sensi+=4*(t+1500)*(t+1500);}
 } else {x.ti=2*dt*dt/137438953472; x.offi=(t-2000)*(t-2000)/16;}
 return x;
}
int main() {
 for (double temp:{-20., -15., 0.,10.,19.99,20.,25.,30.,45.}) {
  Wire.d2=(uint32_t)llround(k[5]*256+(temp*100-2000)*8388608/k[6]);
  auto x=terms(Wire.d2);
  Wire.d1=(uint32_t)llround((1100*81920+x.off-x.offi)*2097152/(x.sens-x.sensi));
  Probe sensor(&Wire); int rc=sensor.read();
  double expected=(Wire.d1*(x.sens-x.sensi)/2097152-(x.off-x.offi))/81920;
  double first=(Wire.d1*x.sens/2097152-x.off)/81920;
  std::cout<<std::setprecision(10)<<"{\"first_order_temperature_C\":"<<temp<<",\"D1\":"<<Wire.d1<<",\"D2\":"<<Wire.d2<<",\"rc\":"<<rc
   <<",\"actual_mbar\":"<<sensor.getPressure()<<",\"first_order_mbar\":"<<first<<",\"datasheet_mbar\":"<<expected
   <<",\"actual_temperature_C\":"<<sensor.getTemperature()<<",\"expected_temperature_C\":"<<(x.temp-x.ti)/100
   <<",\"depth_error_m\":"<<(sensor.getPressure()-expected)/(.99802*9.80665*10)<<"}\n";
 }
}
""")
 subprocess.run(['g++','-std=c++17','-O0','-I'+str(p),'-I'+str(ROOT/'lib/MS5837'),str(p/'probe.cpp'),str(ROOT/'lib/MS5837/MS5837.cpp'),'-o',str(p/'probe')],check=True)
 result = subprocess.run([str(p/'probe')],check=True,text=True,capture_output=True)
 print(result.stdout, end='')
 rows=[json.loads(line) for line in result.stdout.splitlines()]
 failures=[row for row in rows if row['rc'] != 0 or abs(row['actual_mbar']-row['datasheet_mbar']) > 0.02 or abs(row['actual_temperature_C']-row['expected_temperature_C']) > 0.005]
 print(json.dumps({'samples':len(rows), 'failed':len(failures), 'tolerance_mbar':0.02,'temperature_tolerance_C':0.005}))
 sys.exit(bool(failures))
