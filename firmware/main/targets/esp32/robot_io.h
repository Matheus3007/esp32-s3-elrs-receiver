// SPDX-License-Identifier: GPL-3.0-or-later
// ReBot's motors on the ESP32-S3: DShot300 from the RMT hardware, 500 times per second, and the ESC's telemetry wire.
//
//   GPIO 4, 5, 6, 7 -> ESC signal 1, 2, 3, 4      GPIO 2 <- ESC "T"      GND - ESC "-"      ESC "+" is BATTERY VOLTAGE: never to this board
//
// A task on core 1, above the decoder: core 0 switches its interrupts off while it records and replies. Each frame is started by the program, never repeated
// by the hardware: if the program hangs, the ESCs see no signal and stop by themselves after 0.5 s. The link is judged here by the time of the last good packet.
// Low power settings are here too: RBLOW armed idle search clock (low_power.h). RBLOG 1 prints a line per second, RBRF is a heat test (low_power_io.h).
// Commands over USB: RB? | RBCH steer throttle weapon | RBREV steer throttle left right | RBESC left right weapon | RBMAX drive weapon | RBPOLES drive weapon
#pragma once
#include "gen_rest.h"
#include "robot.h"
#include "low_power.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "driver/uart.h"
enum { ROBOT_T_PIN=2, ROBOT_LOST_MS=250, ROBOT_PERIOD_MS=2, ROBOT_CELLS=6 };
#define ROBOT_UART UART_NUM_2
static const uint8_t robot_pin[4]={4,5,6,7};
static robot_cfg_t robot_cfg=ROBOT_DEFAULTS; static robot_t robot={.state=ROBOT_NO_LINK}; static esc_info_t robot_esc[4]; static uint32_t robot_esc_ms[4];
static volatile int robot_chip; static int64_t robot_temp_at;                      // chip temperature, read by the receiver's core
static lp_cfg_t lp_cfg=LP_DEFAULTS; static bool lp_logging;
static met_result_t met_found; static int met_done; static const char *met_text="no";
static unsigned robot_frames, robot_tx_errors, robot_t_ok, robot_t_bad; static const char *robot_fault="not started"; static TaskHandle_t robot_task; static int robot_late_max;
static bool lp_rf_test(int seconds);        // low_power_io.h
static portMUX_TYPE robot_mux=portMUX_INITIALIZER_UNLOCKED;

static rmt_channel_handle_t robot_rmt[4]; static rmt_encoder_handle_t robot_copy[4]; static rmt_symbol_word_t robot_bits[4][16];
static bool robot_init(void) {
    for (int k=0; k<4; k++) {
        const rmt_tx_channel_config_t c={.gpio_num=(gpio_num_t)robot_pin[k],.clk_src=RMT_CLK_SRC_XTAL,.resolution_hz=10000000,.mem_block_symbols=48,.trans_queue_depth=1};
        const rmt_copy_encoder_config_t e={};
        if (rmt_new_tx_channel(&c,&robot_rmt[k])!=ESP_OK || rmt_new_copy_encoder(&e,&robot_copy[k])!=ESP_OK || rmt_enable(robot_rmt[k])!=ESP_OK) { robot_fault="rmt"; return false; }
    }
    const uart_config_t u={.baud_rate=115200,.data_bits=UART_DATA_8_BITS,.parity=UART_PARITY_DISABLE,.stop_bits=UART_STOP_BITS_1,.source_clk=UART_SCLK_XTAL};
    if (uart_driver_install(ROBOT_UART,256,0,0,NULL,0)!=ESP_OK || uart_param_config(ROBOT_UART,&u)!=ESP_OK || uart_set_pin(ROBOT_UART,UART_PIN_NO_CHANGE,ROBOT_T_PIN,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE)!=ESP_OK) robot_fault="T wire";       // the motors work without it
    else { gpio_set_pull_mode((gpio_num_t)ROBOT_T_PIN,GPIO_PULLUP_ONLY); robot_fault=NULL; }
    return true;
}
static void robot_send(const uint16_t v[4], int ask) {
    static const rmt_transmit_config_t t={.flags={.queue_nonblocking=1}};
    for (int k=0; k<4; k++) {
        const uint16_t f=dshot_frame(v[k],k==ask);
        for (int b=0; b<16; b++) { const bool one=f>>(15-b)&1; robot_bits[k][b]=(rmt_symbol_word_t){.level0=1,.duration0=one ? 25 : 12,.level1=0,.duration1=one ? 8 : 21}; }       // 3.3 us per bit
        if (rmt_transmit(robot_rmt[k],robot_copy[k],robot_bits[k],sizeof robot_bits[k],&t)!=ESP_OK) robot_tx_errors++;
    }
    robot_frames++;
}
// One frame for the radio every 200 ms, in turns. The newest of each kind waits in serial_port.h until there is room.
static void robot_report(uint32_t now) {
    static int turn; uint8_t b[16], f[24]; int n=0; uint8_t type=0; esc_info_t e[4]; memcpy(e,robot_esc,sizeof e);
    bool any=false; for (int k=0; k<4; k++) { if (now-robot_esc_ms[k]>1000) e[k].ok=false; any|=e[k].ok; }
    switch (turn++&3) {
    case 0: if (any) { type=0x08; n=crsf_battery(e,ROBOT_CELLS,b); } break;
    case 1: if (any) { type=0x0C; n=crsf_rpm(e,&robot_cfg,b); } break;
    case 2: type=0x0D; n=crsf_temp(e,robot_chip,b); break;
    case 3: type=0x21; n=(robot_chip>=LP_HOT ? snprintf((char *)b,sizeof b,"HOT %dC %s",robot_chip,robot_text[robot.state]) : snprintf((char *)b,sizeof b,"%s %dC",robot_text[robot.state],robot_chip))+1; if (n>(int)sizeof b) n=sizeof b; break;       // shown as flight mode, on every EdgeTX version
    }
    if (!n) return;
    f[0]=0xC8; f[1]=(uint8_t)(n+2); f[2]=type; memcpy(f+3,b,(size_t)n); f[n+3]=crsf_crc8(f+2,(unsigned)n+1); tlm_put(f,n+4);
}
static void robot_run(void *arg) {
    (void)arg; if (!robot_init()) { robot_task=NULL; vTaskDelete(NULL); }
    TickType_t wake=xTaskGetTickCount(); uint32_t turn=0; int asked=-1; int64_t last=esp_timer_get_time();
    for (;;) {
        xTaskDelayUntil(&wake,pdMS_TO_TICKS(ROBOT_PERIOD_MS)); turn++;
        const int64_t t=esp_timer_get_time(); const int gap=(int)(t-last); last=t; if (gap>robot_late_max) robot_late_max=gap;
        uint16_t us[CHANNELS]; robot_in_t in={.us=us}; const uint32_t now=out_clock();
        // No lock: out_values() writes these without one, and dual.mux is not even set up until the link starts. At worst one frame mixes two neighbouring packets.
        for (int k=0; k<CHANNELS; k++) us[k]=out_us[k];
        in.arm=chan_armed; in.packet=ser_packets; in.link=out_seen && (int32_t)(now-out_ms)<=ROBOT_LOST_MS;
        portENTER_CRITICAL(&robot_mux); const robot_cfg_t c=robot_cfg; portEXIT_CRITICAL(&robot_mux);
        robot_step(&c,&robot,&in);
        int ask=-1;
        if (turn%5==0) {                        // every 10 ms the next ESC; its answer takes 1 ms
            uint8_t b[32]; const int n=uart_read_bytes(ROBOT_UART,b,sizeof b,0);
            if (asked>=0 && n>0) { esc_info_t e; if (kiss_read(b,n,&e)) { robot_esc[asked]=e; robot_esc_ms[asked]=now; robot_t_ok++; } else robot_t_bad++; }
            ask=asked=(asked+1)&3;
        }
        robot_send(robot.out,ask);
        if (turn%100==0) robot_report(now);
    }
}
static void robot_start(void) {
    nvs_handle_t h; robot_cfg_t c; size_t n=sizeof c; lp_cfg_t p; size_t m=sizeof p;
    if (nvs_open("elrs",NVS_READONLY,&h)==ESP_OK) { if (nvs_get_blob(h,"robot",&c,&n)==ESP_OK && n==sizeof c && robot_cfg_ok(&c)) robot_cfg=c;
        if (nvs_get_blob(h,"power",&p,&m)==ESP_OK && m==sizeof p && lp_cfg_ok(&p)) lp_cfg=p;
        m=sizeof met_found; if (nvs_get_blob(h,"radiooff",&met_found,&m)!=ESP_OK || m!=sizeof met_found) memset(&met_found,0,sizeof met_found);
        nvs_close(h); }
    if (!robot_task && xTaskCreatePinnedToCore(robot_run,"robot",3072,NULL,6,&robot_task,1)!=pdPASS) { robot_task=NULL; robot_fault="no memory"; }
}
static bool robot_store(const robot_cfg_t *c) {
    nvs_handle_t h; if (robot.armed || !robot_cfg_ok(c) || nvs_open("elrs",NVS_READWRITE,&h)!=ESP_OK) return false;
    const bool ok=nvs_set_blob(h,"robot",c,sizeof *c)==ESP_OK && nvs_commit(h)==ESP_OK; nvs_close(h);
    if (ok) { portENTER_CRITICAL(&robot_mux); robot_cfg=*c; portEXIT_CRITICAL(&robot_mux); }
    return ok;
}
static bool lp_store(const lp_cfg_t *c) {
    nvs_handle_t h; if (robot.armed || !lp_cfg_ok(c) || nvs_open("elrs",NVS_READWRITE,&h)!=ESP_OK) return false;
    const bool ok=nvs_set_blob(h,"power",c,sizeof *c)==ESP_OK && nvs_commit(h)==ESP_OK; nvs_close(h); if (ok) lp_cfg=*c;
    return ok;
}
static void met_store(void) {
    nvs_handle_t h; if (nvs_open("elrs",NVS_READWRITE,&h)!=ESP_OK) return;
    nvs_set_blob(h,"radiooff",&met_found,sizeof met_found); nvs_commit(h); nvs_close(h);
}
static bool robot_command(const char *l) {
    robot_cfg_t c=robot_cfg; int a,b,d,e; bool set=false;
    if (!strcmp(l,"RB?")) {
        char s[480]; const uint32_t now=out_clock();
        int n=snprintf(s,sizeof s,"RBS %s out=%u,%u,%u,%u frames=%u errors=%u gap_us=%d fault=%s chip=%dC link_ms=%d\nRBS ch us",robot_text[robot.state],robot.out[0],robot.out[1],robot.out[2],robot.out[3],
            robot_frames,robot_tx_errors,robot_late_max,robot_fault ? robot_fault : "none",robot_chip,out_seen ? (int)(now-out_ms) : -1); robot_late_max=0;
        for (int k=0; k<8; k++) n+=snprintf(s+n,sizeof s-(size_t)n," %d:%u",k+1,(unsigned)out_us[k]);
        n+=snprintf(s+n,sizeof s-(size_t)n," arm=%d\nRBS cfg ch=%d,%d,%d rev=%d,%d,%d,%d esc=%d,%d,%d max=%d,%d poles=%d,%d\n",(int)chan_armed,c.steer,c.throttle,c.weapon,c.rev_steer,c.rev_throttle,c.rev_left,c.rev_right,c.left,c.right,c.spin,c.drive_max,c.weapon_max,c.drive_poles,c.weapon_poles);
        ELRS_REPLY("%s",s); n=snprintf(s,sizeof s,"RBS T ok=%u bad=%u",robot_t_ok,robot_t_bad);
        for (int k=0; k<4; k++) { const esc_info_t i=robot_esc[k]; if (i.ok && now-robot_esc_ms[k]<1000) n+=snprintf(s+n,sizeof s-(size_t)n," | %d: %d.%02dV %d.%02dA %dC %drpm",k+1,i.volt/100,i.volt%100,i.amp/100,i.amp%100,i.temp,robot_rpm(i.erpm,k&1 ? c.drive_poles : c.weapon_poles)); else n+=snprintf(s+n,sizeof s-(size_t)n," | %d: -",k+1); }
        ELRS_REPLY("%s\n",s); return true;
    }
    if (!strcmp(l,"RBLOW?")) { ELRS_REPLY("RBL cfg armed=%d idle=%d search=%d clock=%d radio_off=%s done=%d\n",lp_cfg.armed,lp_cfg.idle,lp_cfg.search,lp_cfg.clock,met_text,met_done); return true; }
    e=0; if (sscanf(l,"RBLOW %d %d %d %d",&a,&b,&d,&e)>=3) {
        const lp_cfg_t p={(uint8_t)(a>0 && a<9 ? a : 0),(uint8_t)(b>0 && b<9 ? b : 0),(uint8_t)(d!=0),(uint8_t)(e>=0 && e<=3 ? e : 9)};
        const bool ok=lp_store(&p); if (ok && p.clock==3) { memset(&met_found,0,sizeof met_found); met_store(); }         // measure again
        ELRS_REPLY(ok ? "RBOK saved\n" : "RBERR armed, or not: armed and idle 1, 2, 4, 8; search 0, 1; clock 0 to 3\n"); return true; }
    if (sscanf(l,"RBRF %d",&a)==1) { if (!lp_rf_test(a)) ELRS_REPLY("RBERR armed, linked, or not 1 to 1800 s\n"); return true; }
    if (sscanf(l,"RBLOG %d",&a)==1) { lp_logging=a!=0; ELRS_REPLY("RBOK log=%d\n",(int)lp_logging); return true; }
    if (sscanf(l,"RBCH %d %d %d",&a,&b,&d)==3) { c.steer=(uint8_t)a; c.throttle=(uint8_t)b; c.weapon=(uint8_t)d; set=true; }
    else if (sscanf(l,"RBREV %d %d %d %d",&a,&b,&d,&e)==4) { c.rev_steer=a!=0; c.rev_throttle=b!=0; c.rev_left=d!=0; c.rev_right=e!=0; set=true; }
    else if (sscanf(l,"RBESC %d %d %d",&a,&b,&d)==3) { c.left=(uint8_t)a; c.right=(uint8_t)b; c.spin=(uint8_t)d; set=true; }
    else if (sscanf(l,"RBMAX %d %d",&a,&b)==2 && a>=0 && a<=100 && b>=0 && b<=100) { c.drive_max=(uint8_t)a; c.weapon_max=(uint8_t)b; set=true; }
    else if (sscanf(l,"RBPOLES %d %d",&a,&b)==2 && a>=2 && a<=60 && b>=2 && b<=60) { c.drive_poles=(uint8_t)a; c.weapon_poles=(uint8_t)b; set=true; }
    if (!set) { if (strncmp(l,"RB",2)) return false; ELRS_REPLY("RBERR command\n"); return true; }
    ELRS_REPLY(robot_store(&c) ? "RBOK saved\n" : "RBERR armed, or values not allowed\n"); return true;
}
