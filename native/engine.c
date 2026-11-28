/* ContourCNC offline HAL, GPL-3.0-or-later.
 * Uses the unmodified grblHAL interpreter, planner and stepper ISR.
 * Single-thread virtual clock: no Windows scheduling drives a pulse.
 * Output records: signed XYZ pulses / 1 ms, line, spindle flags, RPM.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <io.h>
#include <fcntl.h>
#include "grbl/hal.h"
#include "grbl/grbllib.h"
#include "grbl/protocol.h"
#include "grbl/state_machine.h"

static FILE *input, *output;
static uint64_t clock_ticks, next_irq, next_sample = 16000, records;
#ifndef CONTOUR_PREVIEW_FRAME_LIMIT
#define CONTOUR_PREVIEW_FRAME_LIMIT UINT64_C(43200000)
#endif
static uint32_t period = 16000, input_line = 1, active_line;
static int32_t pulses[3];
static int8_t slot_direction[3];
static uint32_t spindle_flags;
static float spindle_rpm;
static bool timer_on, started, input_eof;
static unsigned blocking_delay_depth;
static on_execute_realtime_ptr core_realtime;
static int32_t initial_counts[3];
static float steps_mm[3] = {200,200,200};
static float velocity[3] = {1000,1000,500}, acceleration[3] = {50,50,30};
static unsigned override_percent = 100;
static FILE *metadata;
static bool stream_mode, hold_requested, resume_pending, program_pause;
static unsigned pending_override, batch_limit, batch_count, hold_zero_slots;
static int32_t batch[64][6], emitted_position[3];
static uint64_t emitted_frames;
#define STREAM_HELD 1u
#define STREAM_DONE 2u
#define STREAM_HOLDING 4u
#define STREAM_PROGRAM_PAUSE 8u
#pragma pack(push,1)
typedef struct { char magic[4]; uint32_t frames, action, feed; } stream_command_t;
typedef struct {
    char magic[4]; uint32_t version, count, flags;
    int32_t position[3]; uint32_t line, feed, spindle;
    float rpm; uint64_t frames;
} stream_reply_t;
#pragma pack(pop)
static void fail(const char *message) { fprintf(stderr,"Line %u: %s\n",input_line-1,message); exit(2); }
static bool held(void) { return state_get()==STATE_HOLD && sys.holding_state==Hold_Complete && !timer_on; }
static unsigned stream_flags(void) {
    return (held() && hold_zero_slots>=20 && !resume_pending ? STREAM_HELD : (hold_requested?STREAM_HOLDING:0)) |
        (program_pause?STREAM_PROGRAM_PAUSE:0);
}
static void receive_command(void) {
    stream_command_t command;
    if(fread(&command,sizeof(command),1,stdin)!=1) exit(4);
    if(memcmp(command.magic,"CMD2",4) || command.frames<1 || command.frames>64 ||
       command.action>3 || command.feed<10 || command.feed>200) fail("Invalid streaming command");
    if(command.action==3) exit(3);
    pending_override=command.feed;
    if(command.action==1) { hold_requested=true; system_set_exec_state_flag(EXEC_FEED_HOLD); }
    if(command.action==2) {
        hold_requested=false; resume_pending=true; program_pause=false; hold_zero_slots=0;
        system_set_exec_state_flag(EXEC_CYCLE_START);
    }
    batch_limit=command.frames; batch_count=0;
}
static void send_reply(unsigned flags) {
    stream_reply_t reply={{'R','S','P','2'},1,batch_count,flags,{0,0,0},active_line,
        sys.override.feed_rate,spindle_flags,spindle_rpm,emitted_frames};
    memcpy(reply.position,emitted_position,sizeof(emitted_position));
    if(fwrite(&reply,sizeof(reply),1,output)!=1 || (batch_count && fwrite(batch,sizeof(batch[0]),batch_count,output)!=batch_count) || fflush(output))
        fail("Streaming output closed");
    batch_count=batch_limit=0;
}
static void emit(void) {
    if(!started) { memset(pulses,0,sizeof(pulses)); memset(slot_direction,0,sizeof(slot_direction)); return; }
    /* The offline artifact size policy is not a lifetime for an active stream.
       A low feed override can legitimately extend a checked job beyond 12 h. */
    if(records == UINT64_MAX) fail("Planner frame counter overflow");
    records++;
    if(!stream_mode && records > CONTOUR_PREVIEW_FRAME_LIMIT)
        fail("Program exceeds 12 hour offline planning limit");
    int32_t row[6] = {pulses[0],pulses[1],pulses[2],(int32_t)active_line,(int32_t)spindle_flags,0};
    memcpy(&row[5],&spindle_rpm,4);
    if(stream_mode) {
        if(!batch_limit) receive_command();
        memcpy(batch[batch_count++],row,sizeof(row));
        for(int a=0;a<3;a++) {
            int64_t position=(int64_t)emitted_position[a]+pulses[a];
            if(position<INT32_MIN || position>INT32_MAX) fail("Streaming position exceeds signed 32-bit controller range");
            emitted_position[a]=(int32_t)position;
        }
        emitted_frames++;
        if(held() && !pulses[0] && !pulses[1] && !pulses[2]) hold_zero_slots++;
        else hold_zero_slots=0;
        if(batch_count==batch_limit || (held() && hold_zero_slots>=20 && !resume_pending)) send_reply(stream_flags());
    } else if(fwrite(row,sizeof(row),1,output)!=1) fail("Cannot write motion plan");
    memset(pulses,0,sizeof(pulses)); memset(slot_direction,0,sizeof(slot_direction));
}
static void advance(uint64_t until) {
    while(clock_ticks < until) {
        uint64_t event = until;
        if(next_sample < event) event=next_sample;
        if(timer_on && next_irq < event) event=next_irq;
        clock_ticks=event;
        if(clock_ticks==next_sample) {
            emit();
            if(next_sample>UINT64_MAX-16000) fail("Planner virtual clock overflow");
            next_sample+=16000;
        }
        if(timer_on && clock_ticks==next_irq) {
            if(clock_ticks>UINT64_MAX-period) fail("Planner interrupt clock overflow");
            next_irq = clock_ticks + period;
            hal.stepper.interrupt_callback();
        }
    }
}
static uint32_t elapsed(void) { return (uint32_t)(clock_ticks/16000); }
static void realtime(sys_state_t state) {
    if(stream_mode && started) {
        if(!batch_limit) receive_command();
        if(pending_override) { plan_feed_override(pending_override,100); pending_override=0; }
        if(held() && hold_zero_slots>=20 && !resume_pending) { send_reply(stream_flags()); return; }
        if(state_get()!=STATE_HOLD) resume_pending=false;
    } else if(started && held()) {
        hold_requested=false; program_pause=false;
        system_set_exec_state_flag(EXEC_CYCLE_START);
    }
    core_realtime(state);
    /* Advance only after input was consumed / planner is backpressured. */
    if(timer_on) advance(next_irq);
    else if(!blocking_delay_depth || state_get()!=STATE_IDLE || hold_requested) {
        if(clock_ticks>UINT64_MAX-16000) fail("Planner virtual clock overflow");
        advance(clock_ticks+16000);
    }
    if(started && input_eof && !timer_on && !plan_get_current_block() && state_get()==STATE_IDLE) {
        if(stream_mode) {
            if(pulses[0] || pulses[1] || pulses[2]) emit();
            if(!batch_limit) receive_command();
            send_reply(STREAM_DONE);
        } else { emit(); fflush(output); }
        exit(0);
    }
    if(state_get() & (STATE_ALARM|STATE_ESTOP)) fail("Planner entered alarm");
}
static void delay_ms(uint32_t ms, void(*callback)(void)) {
    /* Current core callers all request blocking delay (callback==NULL). An
       asynchronous plugin must not silently receive blocking/immediate-callback
       semantics from this host; support needs an explicit scheduler first. */
    if(callback) fail("Asynchronous HAL delay callbacks are not supported by this planner host");
    if(started) {
        uint64_t ticks=(uint64_t)ms*16000;
        if(clock_ticks>UINT64_MAX-ticks) fail("Planner delay clock overflow");
        advance(clock_ticks+ticks);
    }
}
/* The core polls realtime before each blocking dwell increment. That poll
   must service commands without inventing another idle millisecond: delay_ms
   already owns the elapsed time. The linker wrapper leaves the pinned core
   unchanged. Holds still advance/drain and wait for an explicit resume. */
bool __real_delay_sec(float seconds, delaymode_t mode);
bool __wrap_delay_sec(float seconds, delaymode_t mode) {
    blocking_delay_depth++;
    bool ok=__real_delay_sec(seconds,mode);
    blocking_delay_depth--;
    return ok;
}
static void wake(void) {
    if(clock_ticks>UINT64_MAX-period) fail("Planner interrupt clock overflow");
    timer_on=true; next_irq=clock_ticks+period;
}
static void idle(bool clear) { timer_on=false; }
static void cycles(uint32_t ticks) {
    period=ticks ? ticks:1;
    if(clock_ticks>UINT64_MAX-period) fail("Planner interrupt clock overflow");
    next_irq=clock_ticks+period;
}
static void enable(axes_signals_t axes,bool hold) {}
static void pulse(stepper_t *s) {
    active_line = s->exec_block ? s->exec_block->source_line : active_line;
    for(int a=0;a<3;a++) if(s->step_out.bits & (1u<<a)) {
        int direction=(s->dir_out.bits & (1u<<a)) ? -1:1;
        if(slot_direction[a] && slot_direction[a]!=direction) fail("Axis reverses within a 1 ms slot; plan is not representable by PoKeys");
        slot_direction[a]=direction;
        pulses[a]+=direction;
        if(abs(pulses[a])>32767) fail("Pulse count exceeds PoKeys frame capacity");
    }
    s->dir_changed.bits=0;
}
static limit_signals_t limits(void) { return (limit_signals_t){0}; }
static void limits_enable(bool on,axes_signals_t cycle) {}
static control_signals_t controls(void) { return (control_signals_t){0}; }
static coolant_state_t coolant_get(void) { return (coolant_state_t){0}; }
static void coolant_set(coolant_state_t value) { if(started && value.value) fail("Coolant outputs are not configured"); }
static probe_state_t probe_get(void) { return (probe_state_t){0}; }
static void probe_config(bool away,bool probing) {}
static void spindle_set(spindle_ptrs_t *s,spindle_state_t state,float rpm) {
    /* M3/M4/M5 are synchronized by grblHAL. Align a state transition to a
       slot boundary so the hardware sender can use a drained-buffer barrier. */
    if(started && (spindle_flags!=state.value || spindle_rpm!=rpm)) advance(next_sample);
    spindle_flags=state.value; spindle_rpm=state.on ? rpm:0;
}
static spindle_state_t spindle_state_get(spindle_ptrs_t *s) { return (spindle_state_t){.value=spindle_flags}; }
static bool spindle_config(spindle_ptrs_t *s) { return true; }
static void bits_set(volatile uint_fast16_t *p,uint_fast16_t v) { *p|=v; }
static uint_fast16_t bits_clear(volatile uint_fast16_t *p,uint_fast16_t v) { uint_fast16_t old=*p; *p&=~v; return old; }
static uint_fast16_t bits_value(volatile uint_fast16_t *p,uint_fast16_t v) { uint_fast16_t old=*p; *p=v; return old; }
static void noop(void) {}
static uint16_t free_rx(void) { return 1024; }
static uint16_t count_rx(void) { return 0; }
static bool connected(void) { return true; }
static void write_text(const char *text) {
    if(strstr(text,"error:") || strstr(text,"ALARM:") || strstr(text,"Fatal:")) fail(text);
}
static bool write_char(uint8_t ch) { return true; }
static bool enqueue(uint8_t c) { return protocol_enqueue_realtime_command(c); }
static enqueue_realtime_command_ptr set_enqueue(enqueue_realtime_command_ptr handler) { return enqueue; }
static int32_t read_char(void) {
    if(input_eof) return SERIAL_NO_DATA;
    int c=fgetc(input);
    if(c==EOF) { input_eof=true; return SERIAL_NO_DATA; }
    if(c=='\n') input_line++;
    return c;
}
static status_code_t report_status(status_code_t code) {
    if(code) { fprintf(stderr,"Line %u: grblHAL error %d: %s\n",input_line-1,code,errors_get_description(code)); exit(2); }
    if(metadata && started) {
        spindle_t *spindle=gc_state.spindle;
        fprintf(metadata,"{\"line\":%u,\"position\":[%.9g,%.9g,%.9g],\"motion\":%u,\"plane\":%u,\"inches\":%u,\"incremental\":%u,\"feed_mode\":%u,\"feed\":%.9g,\"spindle\":%u,\"rpm\":%.9g,\"tool_length_mode\":%u,\"tool\":%d,\"tool_length\":[%.9g,%.9g,%.9g],\"fixture\":\"G%u\",\"work_offset\":[%.9g,%.9g,%.9g]}\n",
            (unsigned)gc_state.line_number,gc_state.position[0],gc_state.position[1],gc_state.position[2],
            gc_state.modal.motion,gc_state.modal.plane_select,gc_state.modal.units_imperial,gc_state.modal.distance_incremental,
            gc_state.modal.feed_mode,gc_state.feed_rate,spindle?spindle->state.value:0,spindle?spindle->rpm:0,gc_state.modal.tool_offset_mode,
            gc_state.tool?gc_state.tool->tool_id:0,gc_state.modal.tool_length_offset[0],gc_state.modal.tool_length_offset[1],gc_state.modal.tool_length_offset[2],
            54+(unsigned)gc_state.modal.g5x_offset.id,gc_state.modal.g5x_offset.data.coord.values[0],
            gc_state.modal.g5x_offset.data.coord.values[1],gc_state.modal.g5x_offset.data.coord.values[2]);
        fflush(metadata);
    }
    return code;
}
static status_code_t paused(program_flow_t flow,bool check_mode) {
    if(!check_mode) { program_pause=true; hold_requested=true; }
    return Status_Unhandled;
}
static void completed(program_flow_t flow,bool check_mode) {
    /* This worker runs ONE file, unlike a persistent serial controller. The
       core has drained motion and stopped outputs before this callback. Let
       normal reporting/final-frame handling finish, but never read its tail. */
    if(!check_mode && (flow==ProgramFlow_CompletedM2 || flow==ProgramFlow_CompletedM30)) input_eof=true;
}
static void boot(void *data) {
    grbl.report.status_message=report_status;
    if(grbl.tool_table.n_tools!=32) fail("Required tool table is unavailable");
    /* There is no persistent NVS in this host HAL. Initialize numbered entries
       via the core API before the host's explicit G10 tool-table prefix. */
    grbl.tool_table.clear();
    for(int a=0;a<3;a++) sys.position[a]=initial_counts[a];
    memcpy(emitted_position,initial_counts,sizeof(initial_counts));
    sync_position();
    plan_feed_override(override_percent,100);
    started=true;
}
/* M6 is permitted only once, before any motion/output, by the host preflight.
   The operator confirms the installed tool before cycle start. The core applies
   its native tool-table selection; this callback performs no physical change. */
static status_code_t prepared_tool(parser_state_t *state) { return Status_OK; }
static bool setup(settings_t *s) {
    for(int a=0;a<3;a++) {
        s->axis[a].steps_per_mm=steps_mm[a];
        s->axis[a].max_rate=velocity[a];
        s->axis[a].acceleration=acceleration[a]*3600;
    }
    s->homing.flags.enabled=0;
    s->limits.flags.hard_enabled=0;
    s->steppers.dir_invert.mask=0;
    s->steppers.step_invert.mask=0;
    s->pwm_spindle.rpm_max=24000;
    s->tool_change.mode=ToolChange_Manual;
    return true;
}
status_code_t mc_rigid_tapping(plan_line_data_t *p,coord_data_t *t,coord_data_t *v,float pitch,float rpm) { return Status_GcodeUnsupportedCommand; }
bool driver_init(void) {
    hal.info="ContourCNC grblHAL planner"; hal.driver_version="0.3.0";
    hal.driver_setup=setup; hal.rx_buffer_size=1024; hal.f_step_timer=16000000;
    hal.driver_cap.step_pulse_delay=On;
    hal.delay_ms=delay_ms; hal.get_elapsed_ticks=elapsed;
    hal.stepper.wake_up=wake; hal.stepper.go_idle=idle; hal.stepper.enable=enable;
    hal.stepper.cycles_per_tick=cycles; hal.stepper.pulse_start=pulse;
    hal.limits.get_state=limits; hal.limits.enable=limits_enable;
    hal.control.get_state=controls;
    hal.coolant.set_state=coolant_set; hal.coolant.get_state=coolant_get;
    hal.probe.get_state=probe_get; hal.probe.configure=probe_config;
    /* Host owns the initial installed-tool acknowledgement. Advertise the HAL
       handoff so grblHAL delegates M6 to it, rather than requiring a serial
       stream suspension/manual tool changer that does not exist in this HAL. */
    hal.driver_cap.atc=On; hal.tool.change=prepared_tool;
    hal.nvs.type=NVS_None;
    hal.set_bits_atomic=bits_set; hal.clear_bits_atomic=bits_clear; hal.set_value_atomic=bits_value;
    hal.stream.read=read_char; hal.stream.write=write_text; hal.stream.write_all=write_text;
    hal.stream.write_char=write_char; hal.stream.reset_read_buffer=noop; hal.stream.reset_write_buffer=noop;
    hal.stream.cancel_read_buffer=noop; hal.stream.get_rx_buffer_free=free_rx; hal.stream.get_rx_buffer_count=count_rx;
    hal.stream.is_connected=connected; hal.stream.set_enqueue_rt_handler=set_enqueue;
    static const spindle_ptrs_t spindle={.type=SpindleType_VFD,.cap.variable=On,.cap.direction=On,
        .config=spindle_config,.set_state=spindle_set,.get_state=spindle_state_get};
    spindle_register(&spindle,"ContourCNC spindle events");
    core_realtime=grbl.on_execute_realtime; grbl.on_execute_realtime=realtime;
    grbl.on_program_paused=paused;
    grbl.on_program_completed=completed;
    task_run_on_startup(boot,NULL);
    return hal.version==HAL_VERSION;
}
int main(int argc,char **argv) {
#ifdef CONTOUR_ENGINE_TEST_HOOKS
    if(argc==2 && !strcmp(argv[1],"--test-async-delay")) { delay_ms(1,noop); return 99; }
#endif
    if(argc!=16 && argc!=17) { fprintf(stderr,"Usage: contour-engine input output-or-dash steps[3] velocity[3] acceleration[3] initial-counts[3] feed-percent [metadata-jsonl]\n"); return 1; }
    for(int i=0;i<3;i++) {
        steps_mm[i]=strtof(argv[3+i],NULL); velocity[i]=strtof(argv[6+i],NULL);
        acceleration[i]=strtof(argv[9+i],NULL);
        char *end; long long count=strtoll(argv[12+i],&end,10);
        if(*end || count<INT32_MIN || count>INT32_MAX) return 1;
        initial_counts[i]=(int32_t)count;
        if(!isfinite(steps_mm[i]) || steps_mm[i]<=0 || !isfinite(velocity[i]) || velocity[i]<=0 ||
           !isfinite(acceleration[i]) || acceleration[i]<=0) return 1;
    }
    override_percent=atoi(argv[15]); if(override_percent<10 || override_percent>200) return 1;
    stream_mode=strcmp(argv[2],"-")==0;
    if(stream_mode) { _setmode(_fileno(stdin),_O_BINARY); _setmode(_fileno(stdout),_O_BINARY); }
    input=fopen(argv[1],"rb"); output=stream_mode?stdout:fopen(argv[2],"wb");
    if(!input || !output) { perror("Opening plan files"); return 1; }
    if(argc==17 && !(metadata=fopen(argv[16],"w"))) { perror("Opening metadata"); return 1; }
    fwrite(stream_mode?"CTSTRM02":"CTPLAN01",8,1,output); fflush(output);
    grbl_enter(); return 3;
}
