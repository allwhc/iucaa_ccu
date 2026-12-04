#pragma once
#include "Config.h"
#include "MotorController.h"
#include "RelayController.h"
#include "Storage.h"

/*
  Framed ASCII protocol with NMEA-style XOR checksum and seq-numbered ACK/NAK.

  Line framing (both directions):
      <body>*HH\n
  where HH = 2 upper-hex digits = XOR of every character of <body>
  (everything before the '*').  '\r' is ignored.

  Command  (UI -> MC):  <seq>,<CMD>[,arg...]*HH
  Ack      (MC -> UI):  ACK,<seq>*HH
  Nak      (MC -> UI):  NAK,<seq>,<reason>*HH      reason: CRC|SEQ|MOTOR|ARG|UNKNOWN
  Data     (MC -> UI):  DATA,<seq>,<...>*HH        (echoes the query's seq)
  Event    (MC -> UI):  EVT,<...>*HH               (seq = 0, asynchronous)

  seq is 1..65535 (wraps). A checksum may be omitted on INPUT only if the body
  contains no '*', in which case it is accepted but flagged (lenient mode off by
  default -> such lines are NAK,0,CRC). Set REQUIRE_CRC=false to allow them.

  Commands (seq stripped before dispatch):
    PING                 -> ACK + DATA,<seq>,PONG        (connectivity test)
    ID                   -> DATA,<seq>,IUCAA-WALOP-MC,v1
    LED,<0|1|2>          onboard D13 LED: 0=off 1=on 2=blink; no arg = query
    EN,<m> / DIS,<m>     enable / disable driver
    MOVE,<m>,<steps>     relative move (+/-), independent per motor
    GOTO,<m>,<abs>       absolute move to a step position
    ZERO,<m>             define current position as 0 (only when idle)
    SETPOS,<m>,<slot>,<steps>  store a named-position step offset in EEPROM (slot 0..7)
    GETPOS,<m>,<slot>    -> DATA,<seq>,POSDEF,<m>,<slot>,<steps>
    GOSLOT,<m>,<slot>    re-home then move to that slot's stored offset (select filter/angle)
    STOP,<m> / ESTOP     stop one / emergency stop all
    HOME,<m>             start homing
    SPEED,<m>,<sps>      set max speed
    MODE,<m>,<LIN|CIRC>  motion type
    SENSMASK,<m>,<bits>  fitted sensors (b0=L1 b1=L2 b2=HOME)
    SPWR,<m>,<0|1>       sensor power
    INVERT,<m>,<0|1>     direction inversion
    LIMPOL,<m>,<0|1>     limit active-low
    RLY,<r>,<0|1>        relay (r=1..6)
    SETLAMP,<r>,<name>   store lamp name in EEPROM (name = rest of line, <=15 chars)
    GETLAMP,<r>          -> DATA,<seq>,LAMP,<r>,<name>
    GETLAMPS             -> one DATA,LAMP line per relay
    RLYALL,<0|1>         all relays
    POS,<m> / SENS,<m> / STAT,<m> / STATALL   queries
    SAVE / LOAD / DEFAULTS                     EEPROM persistence
*/

#define REQUIRE_CRC true

// Status-LED hooks implemented in the .ino (D13 built-in LED).
extern void    setLedMode(uint8_t m);
extern uint8_t getLedMode();

class SerialProtocol {
public:
  void begin(Stream* cmd, Stream* usb, MotorController* mc,
             RelayController* rc, SystemConfig* cfg) {
    S = cmd; U = usb; M = mc; R = rc; C = cfg; len = 0; ulen = 0;
  }

  void poll() {
    pump(S, buf,  len,  reply);
    if (U && U != S) pump(U, ubuf, ulen, ureply);
  }

  // Asynchronous event to both ports (seq implicitly 0), checksum appended.
  void emit(const String& body) {
    String f = frame(body);
    if (S) { S->print(f); S->print('\n'); }
    if (U && U != S) { U->print(f); U->print('\n'); }
  }

private:
  Stream *S=nullptr, *U=nullptr;
  MotorController* M=nullptr;
  RelayController* R=nullptr;
  SystemConfig*    C=nullptr;
  char buf[112];  uint8_t len=0;   Stream* reply=nullptr;
  char ubuf[112]; uint8_t ulen=0;  Stream* ureply=nullptr;
  Stream* dst=nullptr;             // where current reply goes
  uint16_t curSeq=0;

  // ---- checksum helpers ----
  static uint8_t xorsum(const char* s, uint8_t n){ uint8_t c=0; for(uint8_t i=0;i<n;i++) c^=(uint8_t)s[i]; return c; }
  static void hex2(uint8_t v, char* o){ const char* H="0123456789ABCDEF"; o[0]=H[(v>>4)&0xF]; o[1]=H[v&0xF]; }
  String frame(const String& body){
    char cs[3]; hex2(xorsum(body.c_str(), body.length()), cs); cs[2]=0;
    return body + '*' + cs;
  }

  // ---- line intake with per-stream buffer ----
  void pump(Stream* p, char* b, uint8_t& n, Stream*& rp){
    while (p->available()){
      char c = p->read();
      if (c=='\r') continue;
      if (c=='\n'){ b[n]=0; if(n){ dst=p; handleLine(b,n);} n=0; }
      else if (n < 111) b[n++]=c;
      else n=0; // overflow -> drop line
    }
  }

  // ---- reply primitives (all framed) ----
  void send(const String& body){ if(dst){ String f=frame(body); dst->print(f); dst->print('\n'); } }
  void ack(){ send(String("ACK,")+curSeq); }
  void nak(const __FlashStringHelper* reason){ send(String("NAK,")+curSeq+","+reason); }
  void data(const String& payload){ send(String("DATA,")+curSeq+","+payload); }

  // ---- tokenizer over mutable body ----
  char* tok(char*& p){ if(!p||!*p) return nullptr; char* s=p; char* c=strchr(p,','); if(c){*c=0;p=c+1;} else p=nullptr; return s; }
  bool midx(char* t, uint8_t& m){ if(!t) return false; long v=atol(t); if(v<1||v>NUM_MOTORS) return false; m=(uint8_t)(v-1); return true; }

  // ---- verify checksum + strip seq, then dispatch ----
  void handleLine(char* line, uint8_t n){
    // locate '*'
    char* star = strrchr(line, '*');
    if (star){
      uint8_t bodyLen = (uint8_t)(star - line);
      char* hh = star + 1;
      if (strlen(hh) < 2){ curSeq=0; nak(F("CRC")); return; }
      uint8_t given = (uint8_t)strtoul(hh, nullptr, 16);
      uint8_t calc  = xorsum(line, bodyLen);
      if (given != calc){ curSeq=0; nak(F("CRC")); return; }
      *star = 0;                 // trim checksum, leave body
    } else if (REQUIRE_CRC){
      curSeq=0; nak(F("CRC")); return;
    }

    // first token must be the sequence number
    char* p = line;
    char* seqt = tok(p);
    if (!seqt || !*seqt){ curSeq=0; nak(F("SEQ")); return; }
    char* endp=nullptr; long sv = strtol(seqt,&endp,10);
    if (endp==seqt || sv<0 || sv>65535){ curSeq=0; nak(F("SEQ")); return; }
    curSeq = (uint16_t)sv;

    dispatch(p);               // p now points at CMD[,args...]
  }

  void dispatch(char* p){
    char* cmd = tok(p);
    if(!cmd){ nak(F("ARG")); return; }
    for(char* q=cmd;*q;q++) *q=toupper(*q);
    uint8_t m;

    if(!strcmp(cmd,"PING")){ ack(); data(F("PONG")); return; }
    if(!strcmp(cmd,"ID")){ ack(); data(F("IUCAA-WALOP-MC,v1")); return; }
    if(!strcmp(cmd,"LED")){ char* a=tok(p); if(a){ uint8_t v=(uint8_t)atol(a); if(v>2)v=2; setLedMode(v); ack(); data(String("LED,")+v); } else { ack(); data(String("LED,")+getLedMode()); } return; }
    if(!strcmp(cmd,"EN")){ if(midx(tok(p),m)){M->enable(m);ack();}else nak(F("MOTOR")); return;}
    if(!strcmp(cmd,"DIS")){ if(midx(tok(p),m)){M->disable(m);ack();}else nak(F("MOTOR")); return;}
    if(!strcmp(cmd,"MOVE")){ char* a=(midx(tok(p),m))?tok(p):nullptr; if(a){M->moveRel(m,atol(a));ack();}else nak(F("ARG")); return;}
    if(!strcmp(cmd,"GOTO")){ char* a=(midx(tok(p),m))?tok(p):nullptr; if(a){M->moveTo(m,atol(a));ack();}else nak(F("ARG")); return;}
    if(!strcmp(cmd,"STOP")){ if(midx(tok(p),m)){M->stop(m);ack();}else nak(F("MOTOR")); return;}
    if(!strcmp(cmd,"ZERO")){ if(midx(tok(p),m)){ if(M->isMoving(m)){nak(F("BUSY"));}else{M->zero(m);ack();} }else nak(F("MOTOR")); return;}
    if(!strcmp(cmd,"SETPOS")){ char* st_=(midx(tok(p),m))?tok(p):nullptr; char* a=st_?tok(p):nullptr; if(a){ long s=atol(st_); if(s>=0&&s<NUM_SLOTS){ C->slotOffset[m][s]=atol(a); ack(); } else nak(F("ARG")); } else nak(F("ARG")); return;}
    if(!strcmp(cmd,"GETPOS")){ char* st_=(midx(tok(p),m))?tok(p):nullptr; if(st_){ long s=atol(st_); if(s>=0&&s<NUM_SLOTS){ ack(); data(String("POSDEF,")+(m+1)+","+s+","+C->slotOffset[m][s]); } else nak(F("ARG")); } else nak(F("ARG")); return;}
    if(!strcmp(cmd,"GOSLOT")){ char* st_=(midx(tok(p),m))?tok(p):nullptr; if(st_){ long s=atol(st_); if(s>=0&&s<NUM_SLOTS){ M->gotoSlotOffset(m, C->slotOffset[m][s]); ack(); } else nak(F("ARG")); } else nak(F("ARG")); return;}
    if(!strcmp(cmd,"ESTOP")){ M->emergencyStopAll(); R->allOff(); ack(); emit(F("EVT,ESTOP")); return;}
    if(!strcmp(cmd,"HOME")){ if(midx(tok(p),m)){M->startHoming(m);ack();}else nak(F("MOTOR")); return;}
    if(!strcmp(cmd,"SPEED")){ char* a=(midx(tok(p),m))?tok(p):nullptr; if(a){C->motor[m].maxSpeed=(uint16_t)atol(a);ack();}else nak(F("ARG")); return;}
    if(!strcmp(cmd,"MODE")){ char* a=(midx(tok(p),m))?tok(p):nullptr; if(a){ for(char*q=a;*q;q++)*q=toupper(*q); C->motor[m].motionType=(!strcmp(a,"CIRC")||!strcmp(a,"CIRCULAR"))?MOTION_CIRCULAR:MOTION_LINEAR; ack();}else nak(F("ARG")); return;}
    if(!strcmp(cmd,"SENSMASK")){ char* a=(midx(tok(p),m))?tok(p):nullptr; if(a){C->motor[m].sensorMask=(uint8_t)atol(a)&0x07;ack();}else nak(F("ARG")); return;}
    if(!strcmp(cmd,"SPWR")){ char* a=(midx(tok(p),m))?tok(p):nullptr; if(a){M->setSensorPower(m,atol(a)!=0);ack();}else nak(F("ARG")); return;}
    if(!strcmp(cmd,"INVERT")){ char* a=(midx(tok(p),m))?tok(p):nullptr; if(a){C->motor[m].directionInverted=atol(a)!=0;ack();}else nak(F("ARG")); return;}
    if(!strcmp(cmd,"LIMPOL")){ char* a=(midx(tok(p),m))?tok(p):nullptr; if(a){C->motor[m].limitActiveLow=atol(a)!=0;ack();}else nak(F("ARG")); return;}
    if(!strcmp(cmd,"RLY")){ char* rt=tok(p); char* a=tok(p); if(rt&&a){long r=atol(rt); if(r>=1&&r<=NUM_MOTORS){R->set((uint8_t)(r-1),atol(a)!=0);ack();}else nak(F("MOTOR"));}else nak(F("ARG")); return;}
    if(!strcmp(cmd,"SETLAMP")){ char* rt=tok(p); char* nm=p; /* rest of line = name */ if(rt&&nm&&*nm){ long r=atol(rt); if(r>=1&&r<=NUM_MOTORS){ strncpy(C->lampName[r-1],nm,LAMP_NAME_LEN-1); C->lampName[r-1][LAMP_NAME_LEN-1]=0; ack(); } else nak(F("MOTOR")); } else nak(F("ARG")); return;}
    if(!strcmp(cmd,"GETLAMP")){ char* rt=tok(p); if(rt){ long r=atol(rt); if(r>=1&&r<=NUM_MOTORS){ ack(); data(String("LAMP,")+r+","+C->lampName[r-1]); } else nak(F("MOTOR")); } else nak(F("ARG")); return;}
    if(!strcmp(cmd,"GETLAMPS")){ ack(); for(uint8_t r=0;r<NUM_MOTORS;r++) data(String("LAMP,")+(r+1)+","+C->lampName[r]); return;}
    if(!strcmp(cmd,"RLYALL")){ char* a=tok(p); if(a){bool on=atol(a)!=0; for(uint8_t r=0;r<NUM_MOTORS;r++)R->set(r,on); ack();}else nak(F("ARG")); return;}
    if(!strcmp(cmd,"POS")){ if(midx(tok(p),m)){ ack(); data(String("POS,")+(m+1)+","+M->position(m)); }else nak(F("MOTOR")); return;}
    if(!strcmp(cmd,"SENS")){ if(midx(tok(p),m)){ uint8_t b=M->sensorBits(m); ack(); data(String("SENS,")+(m+1)+","+((b&USE_L1)?1:0)+","+((b&USE_L2)?1:0)+","+((b&USE_HOME)?1:0)); }else nak(F("MOTOR")); return;}
    if(!strcmp(cmd,"STAT")){ if(midx(tok(p),m)){ ack(); statLine(m);}else nak(F("MOTOR")); return;}
    if(!strcmp(cmd,"STATALL")){ ack(); for(uint8_t i=0;i<NUM_MOTORS;i++) statLine(i); data(String("RLY,")+R->bits()); data(String("LED,")+getLedMode()); return;}
    if(!strcmp(cmd,"SAVE")){ Storage::save(*C); ack(); return;}
    if(!strcmp(cmd,"LOAD")){ Storage::load(*C); ack(); return;}
    if(!strcmp(cmd,"DEFAULTS")){ Storage::loadDefaults(*C); Storage::save(*C); ack(); return;}
    nak(F("UNKNOWN"));
  }

  void statLine(uint8_t m){
    MotorState& s=M->state(m);
    data(String("STAT,")+(m+1)+","+(int)M->status(m)+","+s.currentPos+","+(s.homed?1:0)+","+(s.sensorPowered?1:0)+","+C->motor[m].maxSpeed+","+(C->motor[m].motionType==MOTION_CIRCULAR?"CIRC":"LIN"));
  }
};
