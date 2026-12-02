#include "Protocols/moto_wireless.h"
#include "Protocols/station_wifi.h"
#include "Estimation/Gate/gate.h"
#include "moto_app.h"
#include "moto_params.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static char tx[256], request[64], pending[64];
static uint16 length, schema_seq;
static uint32 last_poll, last_att, last_status, last_schema;
static uint8 connected, schema_index, rx_used, dropping;

static void format(const char *pattern,...)
{
    va_list args;
    va_start(args,pattern);
    const int n=vsnprintf(tx,sizeof(tx),pattern,args);
    va_end(args);
    length=(n>0 && n<(int)sizeof(tx)) ? (uint16)n : 0;
}

uint8 moto_wifi_connect(void)
{
    if (!moto_stopped()) return 0;
    length=schema_seq=rx_used=dropping=0;
    pending[0]=0;
    connected=station_wifi_init();
    last_poll=last_att=last_status=last_schema=gate_uptime_ms();
    return connected;
}

void moto_wifi_disconnect(void)
{
    connected=0;
    length=schema_seq=rx_used=dropping=0;
    pending[0]=0;
    station_wifi_disable();
}

uint8 moto_wifi_connected(void) { return connected; }

static void reply(unsigned seq,const char *state,const char *content)
{
    format("rsp:%u,%s,%s\r\n",seq,state,content);
}

static void gate_status(unsigned seq)
{
    gate_observation_t g;
    if (!gate_get(&g))
    {
        reply(seq,"ok","gate_status,NONE");
        return;
    }
    format("rsp:%u,ok,gate_status,%lu,%lu,%u,%lu,%.2f,%.4g,%u,%u,%u,%u,%.1f,%.1f,%.1f,%.1f,0,0,0\r\n",
        seq,(unsigned long)g.sample_seq,(unsigned long)g.age_ms,(unsigned)g.available,
        (unsigned long)g.flags,(double)g.bearing_deg,(double)g.field_norm,
        (unsigned)g.raw[0],(unsigned)g.raw[1],(unsigned)g.raw[2],(unsigned)g.raw[3],
        (double)g.filtered[0],(double)g.filtered[1],(double)g.filtered[2],(double)g.filtered[3]);
}

static void execute(char *line,uint32 now)
{
    char *field[4], *end;
    unsigned count=1, seq=0;
    if (strncmp(line,"cfg:",4)!=0) return;
    field[0]=line+4;
    for (char *q=field[0];*q;++q)
    {
        if (*q!=',') continue;
        if (count==4u) return;
        *q=0; field[count++]=q+1;
    }
    if (count<2u || !field[1][0]) return;
    for (const char *q=field[1];*q;++q)
    {
        if (*q<'0' || *q>'9') return;
        seq=seq*10u+(unsigned)(*q-'0');
        if (seq>65535u) return;
    }
    if (!seq) return;

    if (count==2u && !strcmp(field[0],"hello"))
        reply(seq,"ok","hello,1,tc264-cfg1-v26bal,63");
    else if (count==2u && !strcmp(field[0],"status"))
    {
        last_status=now-200u;
        reply(seq,"ok","status");
    }
    else if (count==2u && !strcmp(field[0],"schema"))
    {
        schema_seq=(uint16)seq;
        schema_index=0;
        last_schema=now-30u;
    }
    else if (count==2u && !strcmp(field[0],"gate_status")) gate_status(seq);
    else if ((count==3u && !strcmp(field[0],"get")) ||
             (count==4u && !strcmp(field[0],"set")))
    {
        unsigned i;
        if (!strcmp(field[2],"bal_zero")) i=moto_active_zero_id();
        else
        {
            for (i=0;i<MP_COUNT;++i)
                if (!strcmp(field[2],moto_parameter_table[i].name)) break;
        }
        if (i==MP_COUNT) { reply(seq,"err","UNKNOWN_PARAM,Unknown name"); return; }
        if (count==3u)
        {
            format("rsp:%u,ok,get,%s,%.9g\r\n",seq,field[2],(double)moto_parameter[i]);
            return;
        }
        if (!moto_stopped()) { reply(seq,"err","RUNNING_LOCKED,Stop required"); return; }
        const double value=strtod(field[3],&end);
        if (end==field[3] || *end || !isfinite(value) || !moto_params_set(i,(float)value))
        {
            reply(seq,"err","INVALID_VALUE,Check type and limits");
            return;
        }
        format("rsp:%u,ok,set,%s,%.9g,APPLIED\r\n",seq,field[2],(double)moto_parameter[i]);
    }
    else reply(seq,"err","UNSUPPORTED,Use board menu");
}

static void receive(const uint8 *bytes,uint16 size,uint32 now)
{
    for (unsigned i=0;i<size;++i)
    {
        const uint8 c=bytes[i];
        if (c=='\n')
        {
            if (rx_used && !dropping)
            {
                request[rx_used]=0;
                if (!strcmp(request,"stop") || !strcmp(request,"STOP")) moto_stop_request();
                else if (!length && !pending[0]) execute(request,now);
                else if (!pending[0] && !strncmp(request,"cfg:",4)) memcpy(pending,request,rx_used+1u);
            }
            rx_used=dropping=0;
        }
        else if (c!='\r' && !dropping)
        {
            if (c<32u || c>126u || rx_used>=sizeof(request)-1u)
                dropping=1;
            else request[rx_used++]=(char)c;
        }
    }
}

void moto_wifi_poll(uint32 now)
{
    uint8 rx[STATION_WIFI_RX_MAX];
    uint16 received=0;
    moto_status_t s;
    if (!connected || now-last_poll<2u) return;
    last_poll=now;
    const int submitted=station_wifi_step((const uint8 *)tx,length,rx,&received,now);
    if (submitted>0) length=0;
    if (received==STATION_WIFI_RX_DROPPED) { rx_used=0; dropping=1; }
    else receive(rx,received,now);
    if (!length && pending[0])
    {
        execute(pending,now);
        pending[0]=0;
    }
    if (length) return;

    if (now-last_status>=200u)
    {
        last_status=now;
        moto_status_snapshot(&s);
        format("stat:%lu,%u,0,0,0,%u,0,0,%u,0,0,%lu,0,0,0\r\n",(unsigned long)now,
            (unsigned)s.active,s.ready?7u:0u,(unsigned)s.ready,(unsigned long)moto_params_revision());
    }
    else if (schema_seq && now-last_schema>=30u)
    {
        last_schema=now;
        if (schema_index<MP_COUNT)
        {
            const unsigned i=schema_index++;
            const moto_parameter_desc *d=&moto_parameter_table[i];
            format("par:%u,%s,%s,%.9g,%.9g,%.9g,%s,%.6g,0\r\n",(unsigned)schema_seq,
                d->name,d->integer?"int":"float",(double)moto_parameter[i],
                (double)d->minimum,(double)d->maximum,d->group,(double)d->step);
        }
        else
        {
            format("rsp:%u,ok,schema,%u\r\n",(unsigned)schema_seq,(unsigned)MP_COUNT);
            schema_seq=0;
        }
    }
    else if (now-last_att>=100u)
    {
        last_att=now;
        moto_status_snapshot(&s);
        format("att:%.3f,%.3f,%.3f\r\n",(double)s.roll,(double)s.pitch,(double)s.yaw);
    }
}
