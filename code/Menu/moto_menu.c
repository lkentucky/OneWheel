#include "zf_common_headfile.h"
#include "Menu/moto_menu.h"
#include "Menu/menu_tree.h"
#include "Estimation/Gate/gate.h"
#include "Estimation/Gate/bearing_candidate.h"
#include "Protocols/moto_wireless.h"
#include "Protocols/station_wifi.h"
#include "moto_app.h"
#include "moto_board.h"
#include "moto_params.h"
#include <math.h>
#include <stdio.h>

enum { PAGE_ROOT, PAGE_BALANCE, PAGE_PID, PAGE_ANGLE, PAGE_RATE, PAGE_ZERO,
       PAGE_ATTITUDE, PAGE_MOTOR, PAGE_GATE, PAGE_WIFI, PAGE_STORAGE };
enum { ACT_BALANCE, ACT_ZERO, ACT_IMU, ACT_WIFI, ACT_SAVE, ACT_LOAD, ACT_DEFAULTS };
#define VISIBLE 7u

static Menu_Item *page, *root, *editing, *confirm;
static const char *notice;
static float draft, zero_sum, zero_min, zero_max;
static uint32 last_draw, notice_ms, confirm_ms, zero_ms, release_ms;
static uint8 dirty, zero_count, zero_axis, zero_pending, ignore_enter, release_seen;

static void show_line(uint16 y,const char *message,uint16 color)
{
    char line[39];
    (void)snprintf(line,sizeof(line),"%-38.38s",message);
    ips200_set_color(color,RGB565_BLACK);
    ips200_show_string(0,y,line);
}

#include "moto_gate_view.inc"

static Menu_Item *folder(Menu_Item *parent,const char *name,uint8 id)
{
    return Menu_Tree_Add(parent,name,MENU_Folder,id,0,0);
}

static void item_param(Menu_Item *parent,unsigned id)
{
    const moto_parameter_desc *d=&moto_parameter_table[id];
    (void)Menu_Tree_Add(parent,d->label,MENU_Parameter,parent->page,0,d);
}

static void action(Menu_Item *parent,const char *name,uint8 id)
{
    (void)Menu_Tree_Add(parent,name,MENU_Action,parent->page,id,0);
}

static void open_page(Menu_Item *next)
{
    page=next;
    editing=confirm=0;
    notice=0;
    zero_pending=0;
    dirty=1;
    ips200_full(RGB565_BLACK);
}

void moto_menu_init(void)
{
    Menu_Tree_Reset();
    root=folder(0,"OneWheel V2.6",PAGE_ROOT);
    Menu_Item *balance=folder(root,"Balance",PAGE_BALANCE);
    action(balance,"Start / Stop",ACT_BALANCE);
    Menu_Item *pid=folder(root,"PID",PAGE_PID);
    Menu_Item *angle=folder(pid,"Angle",PAGE_ANGLE);
    Menu_Item *rate=folder(pid,"Rate",PAGE_RATE);
    for (unsigned i=MP_ANGLE_KP;i<=MP_ANGLE_BREAK;++i) item_param(angle,i);
    for (unsigned i=MP_RATE_KP;i<=MP_PWM_LIMIT;++i) item_param(rate,i);

    Menu_Item *zero=folder(root,"Zero",PAGE_ZERO);
    item_param(zero,MP_AXIS);
    item_param(zero,MP_ZERO);
    action(zero,"Capture level zero",ACT_ZERO);

    Menu_Item *imu_page=folder(root,"Attitude",PAGE_ATTITUDE);
    action(imu_page,"Recalibrate IMU",ACT_IMU);
    (void)folder(root,"Motor",PAGE_MOTOR);
    (void)folder(root,"Gate Debug",PAGE_GATE);
    Menu_Item *wifi=folder(root,"WiFi SPI",PAGE_WIFI);
    action(wifi,"Connect / Disconnect",ACT_WIFI);
    Menu_Item *storage=folder(root,"Storage",PAGE_STORAGE);
    action(storage,"Save to Flash",ACT_SAVE);
    action(storage,"Load saved set",ACT_LOAD);
    action(storage,"Restore defaults",ACT_DEFAULTS);
    open_page(balance);
}

static const char *label_for(const Menu_Item *node,const moto_status_t *s)
{
    if (node->kind!=MENU_Action) return node->name;
    if (node->group==ACT_BALANCE) return s->active ? "Stop" : "Start balance";
    if (node->group==ACT_WIFI) return moto_wifi_connected() ? "Disconnect" : "Connect";
    return node->name;
}

static void draw(uint32 now)
{
    const uint8 axis=(uint8)moto_parameter[MP_AXIS];
    moto_status_t s;
    char line[64];
    moto_status_snapshot(&s);
    (void)snprintf(line,sizeof(line),"%s  |  %s",page->name,s.state);
    show_line(0,line,RGB565_CYAN);

    for (unsigned i=0;i<VISIBLE && page->top+i<page->sons;++i)
    {
        Menu_Item *node=Menu_Tree_Child(page,(uint16)(page->top+i));
        const uint8 chosen=(uint8)(node==page->cursor);
        const char *label=label_for(node,&s);
        if (node->kind==MENU_Parameter)
        {
            const moto_parameter_desc *d=node->data;
            const float v=editing==node?draft:moto_parameter[d-moto_parameter_table];
            if (d->integer) (void)snprintf(line,sizeof(line),"%c %-17s %6.0f",chosen?'>':' ',label,(double)v);
            else
            {
                const float step=Menu_Edit_Step(node,d->step,0,0);
                const int decimals=editing==node ? (int)Menu_Edit_Decimals(step,3u) : 3;
                (void)snprintf(line,sizeof(line),"%c %-17s %8.*f",chosen?'>':' ',label,decimals,(double)v);
            }
        }
        else (void)snprintf(line,sizeof(line),"%c %s",chosen?'>':' ',label);
        show_line((uint16)(24u+i*20u),line,chosen?RGB565_YELLOW:RGB565_WHITE);
    }

    switch (page->page)
    {
    case PAGE_BALANCE:
        (void)snprintf(line,sizeof(line),"%s %+6.2f  Target %+6.2f deg",
            axis?"Pitch":"Roll",(double)(axis?s.pitch:s.roll),(double)moto_parameter[MP_ZERO]);
        show_line(50,line,RGB565_WHITE);
        (void)snprintf(line,sizeof(line),"Rate %+6.1f  Goal %+6.1f dps",
            (double)(axis?s.pitch_rate:s.roll_rate),(double)s.target_rate);
        show_line(72,line,RGB565_WHITE);
        (void)snprintf(line,sizeof(line),"PWM L %u  R %u",(unsigned)s.pwm_left,(unsigned)s.pwm_right);
        show_line(94,line,RGB565_WHITE);
        show_line(116,s.imu_state,s.ready?RGB565_GREEN:RGB565_YELLOW);
        show_line(138,s.imu_fault,RGB565_YELLOW);
        break;
    case PAGE_ZERO:
    case PAGE_ATTITUDE:
        (void)snprintf(line,sizeof(line),"Roll %+7.2f  Pitch %+7.2f",(double)s.roll,(double)s.pitch);
        show_line(92,line,RGB565_WHITE);
        (void)snprintf(line,sizeof(line),"Rate R %+6.1f  P %+6.1f",(double)s.roll_rate,(double)s.pitch_rate);
        show_line(114,line,RGB565_WHITE);
        show_line(136,s.imu_state,s.ready?RGB565_GREEN:RGB565_YELLOW);
        show_line(158,s.imu_fault,RGB565_YELLOW);
        break;
    case PAGE_MOTOR:
        (void)snprintf(line,sizeof(line),"Left  PWM %u DIR %u",(unsigned)s.pwm_left,(unsigned)s.dir_left);
        show_line(30,line,RGB565_WHITE);
        (void)snprintf(line,sizeof(line),"Right PWM %u DIR %u",(unsigned)s.pwm_right,(unsigned)s.dir_right);
        show_line(55,line,RGB565_WHITE);
        (void)snprintf(line,sizeof(line),"ENC L %+d  R %+d /25ms",s.encoder_left,s.encoder_right);
        show_line(80,line,RGB565_WHITE);
        break;
    case PAGE_GATE:
        show_line(20,"LEVEL   RAW      FILTERED",RGB565_CYAN);
        draw_gate();
        break;
    case PAGE_WIFI:
    {
        station_wifi_diag_t d;
        station_wifi_get_diag(&d);
        show_line(54,moto_wifi_connected()?"UDP CONFIGURED":"OFF",moto_wifi_connected()?RGB565_GREEN:RGB565_YELLOW);
        (void)snprintf(line,sizeof(line),"PC %s:%s",STATION_WIFI_PC_IP,STATION_WIFI_PC_PORT);
        show_line(77,line,RGB565_WHITE);
        (void)snprintf(line,sizeof(line),"UDP local %s",STATION_WIFI_LOCAL_PORT);
        show_line(100,line,RGB565_WHITE);
        (void)snprintf(line,sizeof(line),"ACK %lu  ERR %lu",(unsigned long)d.acknowledged,(unsigned long)d.errors);
        show_line(123,line,RGB565_WHITE);
        break;
    }
    case PAGE_STORAGE:
        show_line(100,moto_params_status(),RGB565_WHITE);
        break;
    default: break;
    }

    if (editing)
    {
        const moto_parameter_desc *d=editing->data;
        (void)snprintf(line,sizeof(line),"Step %.3g  Hold K3: change",(double)Menu_Edit_Step(editing,d->step,d->integer,d->integer));
        show_line(186,line,RGB565_YELLOW);
    }
    else if (confirm) show_line(186,"K3 again to confirm",RGB565_YELLOW);
    else if (notice && now-notice_ms<3000u) show_line(186,notice,RGB565_YELLOW);
    else if (zero_pending) show_line(186,"Keep still: sampling zero",RGB565_YELLOW);
    else show_line(186,"",RGB565_WHITE);
    show_line(212,s.active?"K3 Stop":"K1 Up  K2 Down  K3 OK  K4 Back",RGB565_GRAY);
}

static void message(const char *text,uint32 now)
{
    notice=text; notice_ms=now; dirty=1;
}

static void run_action(uint8 id,uint32 now)
{
    if (!moto_stopped())
    {
        message("STOP FIRST",now);
        return;
    }
    switch (id)
    {
    case ACT_BALANCE:
        message(moto_start_request()?"START REQUESTED":"IMU NOT READY",now);
        break;
    case ACT_ZERO:
        zero_axis=(uint8)moto_parameter[MP_AXIS];
        zero_pending=1;
        zero_count=0;
        zero_sum=0;
        zero_ms=now-20u;
        notice=0;
        break;
    case ACT_IMU:
        message(moto_recalibrate_imu()?"IMU CAL STARTED":"IMU INIT FAIL",now);
        break;
    case ACT_WIFI:
        if (moto_wifi_connected())
        {
            moto_wifi_disconnect();
            message("WiFi OFF",now);
        }
        else
        {
            show_line(186,"CONNECTING ...",RGB565_YELLOW);
            const uint8 ok=moto_wifi_connect();
            message(ok?"UDP CONFIGURED":"WiFi CONNECT FAIL",gate_uptime_ms());
        }
        break;
    case ACT_SAVE:
        show_line(186,"SAVING ...",RGB565_YELLOW);
        message(moto_save_parameters()?"SAVED / KEEP STILL":"SAVE FAILED",gate_uptime_ms());
        break;
    case ACT_LOAD:
        message(moto_params_load()?"FLASH SET LOADED":"NO VALID SAVED SET",now);
        break;
    case ACT_DEFAULTS:
        moto_params_defaults();
        message("DEFAULTS LOADED TO RAM",now);
        break;
    default: break;
    }
}

static void capture_zero(uint32 now)
{
    if (!zero_pending || now-zero_ms<20u) return;
    zero_ms=now;
    moto_status_t s;
    moto_status_snapshot(&s);
    const float angle=zero_axis?s.pitch:s.roll;
    const float rate=zero_axis?s.pitch_rate:s.roll_rate;
    if (!moto_stopped() || !s.ready || zero_axis!=(uint8)moto_parameter[MP_AXIS] ||
        !isfinite(angle) || !isfinite(rate) || fabsf(rate)>3.0f)
    {
        zero_pending=0;
        message("ZERO FAILED / KEEP STILL",now);
        return;
    }
    if (zero_count==0u) zero_min=zero_max=angle;
    if (angle<zero_min) zero_min=angle;
    if (angle>zero_max) zero_max=angle;
    if (zero_max-zero_min>.35f)
    {
        zero_pending=0;
        message("ZERO FAILED / CAR MOVED",now);
        return;
    }
    zero_sum+=angle;
    if (++zero_count==40u)
    {
        zero_pending=0;
        message(moto_params_set(MP_ZERO,zero_sum/40.0f)?"ZERO APPLIED TO RAM":"ZERO OUT OF RANGE",now);
    }
}

static uint8 take_key(key_index_enum key)
{
    const uint32 irq=interrupt_global_disable();
    static uint8 long_seen[KEY_NUMBER];
    key_state_enum v=key_get_state(key);
    if (v==KEY_LONG_PRESS)
    {
        if (long_seen[key]) v=KEY_RELEASE;
        long_seen[key]=1;
    }
    else
    {
        long_seen[key]=0;
        if (v==KEY_SHORT_PRESS) key_clear_state(key);
    }
    interrupt_global_enable(irq);
    return (uint8)v;
}

void moto_menu_poll(uint32 now)
{
    const uint8 up=take_key(KEY_1), down=take_key(KEY_2), back=take_key(KEY_4);
    uint8 enter=take_key(KEY_3);
    if (moto_take_stop_key()) { ignore_enter=1; release_seen=0; }
    if (ignore_enter)
    {
        enter=KEY_RELEASE;
        if (gpio_get_level(MOTO_KEY_STOP_PIN)==GPIO_LOW) release_seen=0;
        else if (!release_seen) { release_seen=1; release_ms=now; }
        else if (now-release_ms>=20u) ignore_enter=0;
    }

    if (!moto_stopped())
    {
        if (back==KEY_SHORT_PRESS) moto_stop_request();
    }
    else
    {
        if (confirm && now-confirm_ms>=3000u) { confirm=0; dirty=1; }
        if (up || down || back) { confirm=0; zero_pending=0; }
        if (back==KEY_SHORT_PRESS)
        {
            if (editing) { editing=0; dirty=1; }
            else if (page->Father) open_page(page->Father);
        }
        else if (editing)
        {
            const moto_parameter_desc *d=editing->data;
            if (up==KEY_SHORT_PRESS || down==KEY_SHORT_PRESS)
            {
                draft+=(up==KEY_SHORT_PRESS?1.0f:-1.0f)*Menu_Edit_Step(editing,d->step,d->integer,d->integer);
                if (draft<d->minimum) draft=d->minimum;
                if (draft>d->maximum) draft=d->maximum;
                dirty=1;
            }
            if (enter==KEY_LONG_PRESS)
            {
                (void)Menu_Edit_Cycle(editing,d->step,d->integer,d->integer);
                dirty=1;
            }
            if (enter==KEY_SHORT_PRESS)
            {
                message(moto_params_set((unsigned)(d-moto_parameter_table),draft)?"APPLIED TO RAM":"INVALID VALUE",now);
                editing=0;
            }
        }
        else if (up==KEY_SHORT_PRESS || down==KEY_SHORT_PRESS)
        {
            Menu_Tree_Move(page,up==KEY_SHORT_PRESS?-1:1,VISIBLE);
            dirty=1;
        }
        else if (enter==KEY_SHORT_PRESS && page->cursor)
        {
            Menu_Item *node=page->cursor;
            if (node->kind==MENU_Folder) open_page(node);
            else if (node->kind==MENU_Parameter)
            {
                const moto_parameter_desc *d=node->data;
                editing=node;
                draft=moto_parameter[d-moto_parameter_table];
                dirty=1;
            }
            else if (node->kind==MENU_Action)
            {
                if (node->group==ACT_WIFI || confirm==node)
                {
                    confirm=0;
                    run_action(node->group,now);
                    now=gate_uptime_ms();
                    dirty=1;
                }
                else { confirm=node; confirm_ms=now; dirty=1; }
            }
        }
    }
    capture_zero(now);
    if (dirty || now-last_draw>=125u)
    {
        last_draw=now;
        dirty=0;
        draw(now);
    }
}
