// Host stand-in for the ESP32 used by run_e2e.py. Build from aeris/sim:
//   g++ -std=c++17 -O2 -I../firmware/aeris_esp32 esp32_sim.cpp ../firmware/aeris_esp32/fault_manager.cpp -o esp32_sim
// Host stand-in for the ESP32: same fault manager, CRC and frame format.
#include "fault_manager.h"
#include "crc16.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <thread>
#include <unistd.h>
using namespace aeris;
static uint32_t ms0;
static uint32_t millis(){ return (uint32_t)(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()) - ms0; }
int fd; std::string rx;
void sendFrame(std::string body, int& flips, uint32_t seq){ char t[8]; snprintf(t,8,"*%04X",crc16_ccitt((const uint8_t*)body.data(),body.size())); std::string f="$"+body+t; if(flips>0){flips--; int pos=1+seq%body.size(); f[pos]^=1;} f+="\r\n"; if (write(fd,f.data(),f.size()) < 0) {} }
std::string fmt(float v){ if(std::isnan(v)) return "nan"; char b[16]; snprintf(b,16,"%.2f",v); return b; }
int main(int argc,char**argv){
  fd=atoi(argv[1]); const char* pwr=argv[2]; fcntl(fd,F_SETFL,O_NONBLOCK);
  bool boot_wdt=false;
 restart:
  ms0=0; ms0=millis();
  FaultManager fm; enum Inj{None,Range,Spike,Stuck,Drift,Flicker,Dead}; Inj inj[3]={None,None,None}; float drift[3]={0,0,0}; Sample frozen[3]; bool fz[3]={0,0,0}; unsigned fl[3]={0,0,0};
  int flips=0; uint32_t mute=0, seq=0; bool hang=false; int tick=0; Output o; float raw[3]; uint32_t aOffSince=0; bool aReady=true;
  { int z=0; sendFrame(std::string("BOOT,")+(boot_wdt?"TASK_WDT":"POWERON"),z,0); }
  uint32_t nextTx=0;
  for(;;){
    uint32_t now=millis(); tick++;
    char buf[256]; int n=read(fd,buf,sizeof buf); if(n>0) rx.append(buf,n);
    size_t p; while((p=rx.find('\n'))!=std::string::npos){ std::string line=rx.substr(0,p); rx.erase(0,p+1);
      size_t st=line.rfind('*'); if(line.empty()||line[0]!='!'||st==std::string::npos) continue; std::string body=line.substr(1,st-1);
      if(crc16_ccitt((const uint8_t*)body.data(),body.size())!=strtoul(line.substr(st+1).c_str(),0,16)) continue;
      if(body=="CLEAR"){for(int i=0;i<3;i++){inj[i]=None;drift[i]=0;fz[i]=0;fl[i]=0;}}
      else if(body.rfind("INJ ",0)==0){int i=body[4]-'A'; std::string m=body.substr(6); inj[i]=m=="RANGE"?Range:m=="SPIKE"?Spike:m=="STUCK"?Stuck:m=="DRIFT"?Drift:m=="FLICKER"?Flicker:m=="DEAD"?Dead:None; drift[i]=0;fz[i]=0;fl[i]=0;}
      else if(body.rfind("BITFLIP ",0)==0) flips=atoi(body.c_str()+8);
      else if(body.rfind("MUTE ",0)==0) mute=now+atoi(body.c_str()+5);
      else if(body=="HANG") hang=true; }
    if(hang){ std::this_thread::sleep_for(std::chrono::milliseconds(2000)); boot_wdt=true; goto restart; }
    // sensor A power from file
    char c='1'; FILE* f=fopen(pwr,"r"); if(f){c=fgetc(f);fclose(f);} bool aOn=c!='0';
    if(!aOn){aReady=false; aOffSince=now;} else if(!aReady && now-aOffSince>300) aReady=true; // re-init delay
    Sample s[3];
    for(int i=0;i<3;i++){ float noise=0.01f*((tick*7+i*3)%5-2); s[i]={true,23.0f+noise,101325.0f+(float)((tick*13+i*5)%9)}; }
    if(!aReady) s[0].fresh=false;
    for(int i=0;i<3;i++){ if(!s[i].fresh) continue; switch(inj[i]){case Range:s[i].value=150;break;case Spike:s[i].value+=20;inj[i]=None;break;case Stuck:if(!fz[i]){frozen[i]=s[i];fz[i]=1;}s[i]=frozen[i];break;case Drift:drift[i]+=0.02f;s[i].value+=drift[i];break;case Flicker:if((fl[i]++/3)%2==0)s[i].value=150;break;case Dead:s[i].fresh=false;break;default:break;} raw[i]=s[i].value; }
    for(int i=0;i<3;i++) if(!s[i].fresh) raw[i]=NAN;
    o=fm.update(now,s);
    if((int32_t)(now-nextTx)>=0){ nextTx=now+100; if((int32_t)(now-mute)>=0){ std::string h; for(int i=0;i<3;i++) h+=healthCode(fm.status(i).health);
      std::string body="AER,"+std::to_string(seq++)+","+std::to_string(now)+","+fmt(raw[0])+","+fmt(raw[1])+","+fmt(raw[2])+","+h+","+std::to_string(o.voteMask)+","+(o.valid?fmt(o.value):"nan")+","+stateName(o.state)+","+std::to_string(o.failovers)+","+std::to_string(o.lastLatencyMs)+","+(o.lastExcluded>=0?std::string(1,"ABC"[o.lastExcluded])+":"+healthCode(o.lastCause):"-");
      sendFrame(body,flips,seq);} }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}
