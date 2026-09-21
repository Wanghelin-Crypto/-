/* Referee stream handling follows SPR's A5/header CRC8/frame CRC16 protocol.
 * Parse explicit little-endian fields; never memcpy an unverified packed struct. */
#include "control_bridge.h"
#include <string.h>
#include <math.h>
#define SW_UP 1
#define SW_DOWN 2
#define SW_MID 3
#define KEY_R (1U<<8)
#define KEY_F (1U<<9)
#define KEY_Q (1U<<6)
#define KEY_CTRL (1U<<5)
#define SOURCE_KEYS ((1U<<4)|KEY_CTRL|KEY_R)
/* A raw status of 3 is not generally an enabled DM status. Only the two
 * commissioned high-ID motors have the observed full-ID header alias. This
 * alias alone cannot prove enabled/disabled; operator arming, startup enable,
 * fresh feedback and IMU checks remain mandatory. Never accept fault headers. */
int ControlDmFeedbackReady(uint8_t can,uint16_t motor_id,uint8_t raw_state) {
    if(raw_state==1)return 1;
#if CONTROL_DM_HEADER_ID_COMPAT
    if(can==1 && (motor_id==0x30 || motor_id==0x31) &&
       raw_state==3)return 1;
#endif
    return 0;
}
float ControlClamp(float v,float lo,float hi) { return v<lo?lo:(v>hi?hi:v); }
float ControlWrap(float v) {
    if (!(v>=-100.0f && v<=100.0f)) return 0;
    while(v>3.141592654f)v-=6.283185307f;
    while(v<-3.141592654f)v+=6.283185307f;
    return v;
}
static float axis(int16_t v) {
    if(v>=-30 && v<=30)return 0;
    return ControlClamp((v>0?v-30:v+30)/630.0f,-1,1);
}
static int valid_rc(const ControlInput *r) {
    if(!r->online || r->sw[0]<1 || r->sw[0]>3 || r->sw[1]<1 || r->sw[1]>3)return 0;
    for(unsigned i=0;i<4;i++)if(r->ch[i]<-700 || r->ch[i]>700)return 0;
    return 1;
}
void ControlDisarm(ControlSelector *s) {
    s->stopped_seen=0; s->neutral_tracking=0; s->fire_armed=0;
    s->keyboard_enabled=0; s->keyboard_spin=0;
    s->command.enabled=0; s->command.chassis_mode=0; s->command.fire=0;
    s->command.yaw=s->command.pitch=0; s->command.x=s->command.y=0;
    s->command.height=0; s->command.height_mode=0;
    s->height_mode=s->stick_mode_valid=s->right_stick_ready=0;
}
void ControlSelect(ControlSelector *s,const ControlInput *rc,const ControlInput *ref,uint32_t now) {
    ControlCommand c={0};
    uint8_t rc_ok=(uint8_t)valid_rc(rc), serial_ok=ref->online;
    int stopped=!s->command.enabled;
    int chord=rc_ok && rc->sw[CONTROL_LEFT_SWITCH]==SW_DOWN && rc->sw[CONTROL_RIGHT_SWITCH]==SW_MID &&
              rc->ch[2]<-550 && rc->ch[3]<-550 && rc->ch[0]>550 && rc->ch[1]<-550;
    uint16_t switch_keys=serial_ok?ref->keys:0;
    int key_switch=(switch_keys & SOURCE_KEYS)==SOURCE_KEYS && (s->switch_keys & SOURCE_KEYS)!=SOURCE_KEYS;
    int request=0;
    s->switch_keys=switch_keys;
    if(chord && stopped) {
        if(!s->chord_tracking) { s->chord_tracking=1; s->chord_since=now; }
        if(!s->chord_latched && (uint32_t)(now-s->chord_since)>=CONTROL_SOURCE_HOLD_MS) {
            request=1; s->chord_latched=1;
        }
    } else { s->chord_tracking=0; s->chord_latched=0; }
    if(stopped && key_switch)request=1;
    if(request) {
        s->source^=1; s->command.epoch++;
        ControlDisarm(s); s->old_keys=ref->keys;
        s->command.source=s->source;
        return;
    }
    c.source=s->source; c.epoch=s->command.epoch;
    const ControlInput *r=s->source==CONTROL_DR16?rc:ref;
    int online=s->source==CONTROL_DR16?rc_ok:serial_ok;
    if(!online) { ControlDisarm(s); s->old_keys=0; s->command.source=s->source; return; }
    if(s->source==CONTROL_DR16) {
        int stop=r->sw[CONTROL_LEFT_SWITCH]==SW_DOWN;
        /* Left DOWN alone authorizes the next enable. Fire has its own
         * neutral interlock; stick centre offsets cannot lock out the gimbal. */
        int neutral=stop;
        if(stop) {
            s->fire_armed=0;
            s->height_mode=s->stick_mode_valid=s->right_stick_ready=0;
            if(!neutral)s->neutral_tracking=0;
            else {
                if(!s->neutral_tracking){s->neutral_tracking=1;s->neutral_since=now;}
                if((uint32_t)(now-s->neutral_since)>=CONTROL_ARM_NEUTRAL_MS)s->stopped_seen=1;
            }
        } else if(s->stopped_seen) {
            c.enabled=1; c.chassis_mode=r->sw[CONTROL_LEFT_SWITCH]==SW_UP?4:3;
            c.yaw=r->ch[2]; c.pitch=r->ch[3];
            c.height_mode=r->sw[CONTROL_RIGHT_SWITCH]==SW_UP;
            /* Changing stick purpose never reuses a held travel/height input.
             * Re-centre both right axes once; gimbal and spin stay available. */
            if(!s->stick_mode_valid || s->height_mode!=c.height_mode) {
                s->height_mode=c.height_mode; s->stick_mode_valid=1;
                s->right_stick_ready=0;
            }
            if(axis(r->ch[0])==0 && axis(r->ch[1])==0)s->right_stick_ready=1;
            if(s->right_stick_ready) {
                if(c.height_mode)c.height=(int16_t)(axis(r->ch[1])*660.0f);
                else {c.x=axis(r->ch[0]); c.y=axis(r->ch[1]);}
            }
            if(r->sw[CONTROL_RIGHT_SWITCH]==SW_MID)s->fire_armed=1;
            if(c.height_mode)s->fire_armed=0;
            if(s->fire_armed && r->sw[CONTROL_RIGHT_SWITCH]==SW_DOWN)c.fire=CONTROL_FIRE_BURST;
        }
    } else {
        uint16_t rising=(uint16_t)(r->keys & ~s->old_keys);
        int stop=(r->keys & KEY_F)!=0 || (rc_ok && rc->sw[CONTROL_LEFT_SWITCH]==SW_DOWN);
        int neutral=stop && !(r->keys&15U) && !r->left && !r->right && !r->mouse_x && !r->mouse_y;
        if(stop) {
            s->keyboard_enabled=0; s->keyboard_spin=0; s->fire_armed=0;
            if(!neutral)s->neutral_tracking=0;
            else {
                if(!s->neutral_tracking){s->neutral_tracking=1;s->neutral_since=now;}
                if((uint32_t)(now-s->neutral_since)>=CONTROL_ARM_NEUTRAL_MS)s->stopped_seen=1;
            }
        } else {
            if((rising&KEY_R) && !(r->keys&KEY_CTRL) && s->stopped_seen)s->keyboard_enabled=1;
            if(s->keyboard_enabled && (rising&KEY_Q))s->keyboard_spin^=1;
        }
        if(s->keyboard_enabled) {
            c.enabled=1; c.chassis_mode=s->keyboard_spin?4:3;
            c.y=(float)((r->keys&1U)!=0)-(float)((r->keys&2U)!=0);
            c.x=s->keyboard_spin?((float)((r->keys&8U)!=0)-(float)((r->keys&4U)!=0)):0;
            c.yaw=(int16_t)ControlClamp(r->mouse_x*CONTROL_MOUSE_YAW_SCALE,-660,660);
            c.pitch=(int16_t)ControlClamp(r->mouse_y*CONTROL_MOUSE_PITCH_SCALE,-660,660);
            if(!r->left)s->fire_armed=1;
            if(s->fire_armed && r->left)c.fire=(r->keys&KEY_CTRL)?CONTROL_FIRE_BURST:CONTROL_FIRE_SINGLE;
        }
        s->old_keys=r->keys;
    }
    s->command=c;
}
static uint16_t u16(const uint8_t *p) { return (uint16_t)(p[0]|((uint16_t)p[1]<<8)); }
static uint8_t crc8(const uint8_t *p,unsigned n) {
    uint8_t c=0xff;while(n--){c^=*p++;for(unsigned i=0;i<8;i++)c=(c&1)?(c>>1)^0x8c:c>>1;}return c;
}
static uint16_t crc16(const uint8_t *p,unsigned n) {
    uint16_t c=0xffff;while(n--){c^=*p++;for(unsigned i=0;i<8;i++)c=(c&1)?(c>>1)^0x8408:c>>1;}return c;
}
void ControlRefereeFeed(ControlReferee *p,uint8_t byte,uint32_t now) {
    if((uint32_t)(now-p->byte_ms)>30U)p->used=0;
    p->byte_ms=now;
    if(p->used==sizeof(p->bytes))p->used=0;
    p->bytes[p->used++]=byte;
    while(p->used) {
        unsigned len,total,cmd; uint8_t *d=p->bytes+7;
        if(p->bytes[0]!=0xa5)goto discard;
        if(p->used<5)return;
        len=u16(p->bytes+1); total=len+9U;
        if(crc8(p->bytes,4)!=p->bytes[4] || total>sizeof(p->bytes))goto discard;
        if(p->used<total)return;
        if(crc16(p->bytes,total-2)!=u16(p->bytes+total-2))goto discard;
        cmd=u16(p->bytes+5);
        if(cmd==0x0304 && len==12 && d[6]<=1 && d[7]<=1) {
            p->input.mouse_x=(int16_t)u16(d);p->input.mouse_y=(int16_t)u16(d+2);
            p->input.left=d[6];p->input.right=d[7];p->input.keys=u16(d+8);
            p->input.online=1;p->control_ms=now;p->count++;
        } else if(cmd==0x0201 && len==13) {
            p->cooling=u16(d+6);p->heat_limit=u16(d+8);p->shooter_power=(d[12]>>2)&1;
            p->status_ms=now;p->status_seen=1;
        } else if(cmd==0x0202 && len==16) {
            p->heat=u16(d+10);p->heat_ms=now;p->heat_seen=1;
        }
        p->used=(uint16_t)(p->used-total);memmove(p->bytes,p->bytes+total,p->used);continue;
discard:
        p->rejected++;p->used--;memmove(p->bytes,p->bytes+1,p->used);
    }
}
static void put16(uint8_t *p,float v) {
    if(!(v>=-32768.0f && v<=32767.0f))v=0;
    int16_t n=(int16_t)v;p[0]=(uint8_t)n;p[1]=(uint8_t)((uint16_t)n>>8);
}
void ControlPackChassis(uint8_t out[3][8],uint8_t mode,uint8_t running,uint8_t friction,
                        float x,float y,float relative,float left,float right,float pitch) {
    memset(out,0,24);out[0][0]=(running?8:0)|(friction?16:0);out[0][1]=mode;
    if(mode){put16(out[1],ControlClamp(x,-1,1)*1000);put16(out[1]+2,ControlClamp(y,-1,1)*1000);}
    put16(out[1]+6,ControlWrap(relative)*1000);
    put16(out[2],left);put16(out[2]+2,right);put16(out[2]+4,pitch*1000);
}
static void current(uint8_t *out,unsigned id,float amps,float limit) {
    if(id<1 || id>4)return;
    int16_t n=(int16_t)ControlClamp(amps,-limit,limit);
    out[(id-1)*2]=(uint8_t)((uint16_t)n>>8);out[(id-1)*2+1]=(uint8_t)n;
}
void ControlPackCurrents(uint8_t out[8],float right,float left,float feeder,uint8_t can) {
    memset(out,0,8);
    if(can==1)current(out,CONTROL_FEEDER_ESC_ID,feeder,CONTROL_FEEDER_MAX_CURRENT);
    if(can==2){current(out,CONTROL_FRIC_RIGHT_ID,right,16000);current(out,CONTROL_FRIC_LEFT_ID,left,16000);}
}
/* 0 feeder CAN1, 1 friction CAN2, 2 mode, 3 motion, 4 telemetry.
 * Single gimbal-task consumer; failed submissions keep only the latest value. */
const uint16_t control_tx_ids[5]={0x200,0x200,0x400,0x401,0x402};
void ControlTxOffer(ControlTxQueue *q,unsigned slot,const uint8_t d[8],uint32_t now) {
    if(slot>=5)return;
    if(q->slot[slot].pending)q->replaced++;
    memcpy(q->slot[slot].data,d,8);q->slot[slot].pending=1;q->slot[slot].queued_ms=now;
}
int ControlTxNext(ControlTxQueue *q,uint8_t bus) {
    static const uint8_t order[4]={0,3,2,4};
    if(bus==2)return q->slot[1].pending?1:-1;
    if(q->slot[2].pending && q->slot[2].data[1]==0)return 2;
    /* Feeder deadline is 2 ms; round-robin would skip one in every ten
     * periods when board mode/motion updates arrive together. */
    for(unsigned i=0;i<4;i++){unsigned n=order[i];if(q->slot[n].pending)return (int)n;}
    return -1;
}
void ControlTxDone(ControlTxQueue *q,unsigned slot,uint8_t success) {
    if(!success){q->busy++;return;}
    q->slot[slot].pending=0;q->sent[slot]++;
}
