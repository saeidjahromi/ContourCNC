/* ContourCNC's narrow C ABI over the official PoKeysLib.
   No discovery, connection, configuration write or movement occurs at load.
   Calls are serialized by one motion-service owner; this DLL is not thread safe. */
#include "pokeys_bridge.h"
#include <windows.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#define POKEYSDLL
#include "PoKeysLib.h"
#ifdef PKC_TRANSPORT_DIAGNOSTICS
POKEYSDECL int32_t PK_GetEthernetDiagnostic(sPoKeysDevice *device,char *output,uint32_t capacity);
POKEYSDECL int32_t PK_GetEthernetConnectionDiagnostic(char *output,uint32_t capacity);
POKEYSDECL void PK_SetEthernetMotionReadyDeadline(sPoKeysDevice *device,uint64_t deadline);
POKEYSDECL void PK_SetEthernetMotionWait(sPoKeysDevice *device,uint64_t deadline,pkc_cancel_probe probe,void *user);
POKEYSDECL uint32_t PK_GetEthernetWaitOutcome(sPoKeysDevice *device);
#endif

typedef struct {
    sPoKeysDevice *dev;
    int verified, armed, faulted, owns_outputs, streaming, draining, output_mapping_validated;
    int status_known;
    pkc_expectation expected;
    int64_t target[8];
    ULONGLONG buffer_end, drain_deadline;
    int strict_call; /* Inside probing, first-jog or spindle-test calls: strict reply limit. */
    double spindle_rpm;
    int spindle_direction;
    uint8_t original_axis_config[8], gated_axis_config[8];
    uint32_t gating_changed_mask, gating_axes;
    /* Configuration last verified (Prepare/verify) or armed on this connection: what Reset after
       a stop compares against. Its live output fields are ignored there. */
    pkc_config reference_config; int reference_known;
    int first_jog_active, first_jog_used, first_jog_submit;
    int32_t *first_jog_frames;
    uint32_t first_jog_count, first_jog_cursor;
    ULONGLONG first_jog_deadline;
    int held, hold_pending, hold_poll, reference_invalidated, stop_confirmed, motion_ack_uncertain;
    int fault_code;
    uint32_t trailing_zero_slots, last_requested_slots, last_accepted_slots;
    uint64_t accepted_slots, submitted_batches, last_transfer_us, max_transfer_us;
    /* Stationary read tolerance: retry count, and the probe pin's configuration as last
       read (it cannot change between polls 25 ms apart; refreshed every 500 ms). */
    uint32_t read_retries, probe_cfg_pin;
    uint8_t probe_cfg_function, probe_cfg_filter;
    ULONGLONG probe_cfg_at;
    int probe_active, probe_submit, probe_capture_started, probe_stopping;
    int32_t *probe_frames, probe_initial[8], probe_end_z, probe_direction;
    uint32_t probe_count, probe_cursor;
    ULONGLONG probe_deadline, probe_stop_deadline;
    pkc_probe_mapping probe_mapping;
    pkc_probe_result probe_result;
    uint32_t runtime_generator, runtime_capacity;
    int spindle_test_active, spindle_test_used;
    ULONGLONG spindle_test_deadline;
    int32_t spindle_test_positions[8];
    char error[1024];
} context;

static ULONGLONG microseconds(void) {
    LARGE_INTEGER counter, frequency;
    QueryPerformanceCounter(&counter); QueryPerformanceFrequency(&frequency);
    return ((ULONGLONG)counter.QuadPart/(ULONGLONG)frequency.QuadPart)*1000000u +
        (((ULONGLONG)counter.QuadPart%(ULONGLONG)frequency.QuadPart)*1000000u)/(ULONGLONG)frequency.QuadPart;
}

static int fail(context *c, int code, const char *message) {
    if (c) snprintf(c->error, sizeof(c->error), "%s", message);
    return code;
}
static int connected(context *c) {
    return c && c->dev ? PKC_OK : fail(c, PKC_NOT_CONNECTED, "No PoKeys connection");
}
static int run_output(context *c, int on) {
    uint8_t value=(uint8_t)(on?c->expected.enable_active_high:!c->expected.enable_active_high);
    if(c->expected.enable_pe_output>=0) {
        uint8_t old_relay, wanted, mask=(uint8_t)(1u<<c->expected.enable_pe_output);
        if(PK_PEv2_ExternalOutputsGet(c->dev)!=PK_OK) {
            /* Turning OFF must not depend on a read: send OFF from the last known outputs, and
               still report the result as unconfirmed. */
            if(!on) {
                c->dev->PEv2.ExternalOCOutputs=(uint8_t)((c->dev->PEv2.ExternalOCOutputs&~mask)|(value?mask:0));
                (void)PK_PEv2_ExternalOutputsSet(c->dev);
            }
            return -1;
        }
        old_relay=c->dev->PEv2.ExternalRelayOutputs;
        wanted=(uint8_t)((c->dev->PEv2.ExternalOCOutputs&~mask)|(value?mask:0));
        c->dev->PEv2.ExternalOCOutputs=wanted;
        if(PK_PEv2_ExternalOutputsSet(c->dev)!=PK_OK || PK_PEv2_ExternalOutputsGet(c->dev)!=PK_OK)
            return -1;
        return c->dev->PEv2.ExternalOCOutputs==wanted && c->dev->PEv2.ExternalRelayOutputs==old_relay?0:-1;
    }
    if(PK_DigitalIOSetSingle(c->dev,(uint8_t)(c->expected.enable_pin-1),value)!=PK_OK) return -1; /* A write, not a read. */
    {
        uint8_t readback=0;
        if(PK_DigitalIOGetSingle(c->dev,(uint8_t)(c->expected.enable_pin-1),&readback)!=PK_OK || readback!=value)
            return -1;
    }
    return 0;
}
static int spindle_off(context *c) {
    int result=0;
    if (!c->output_mapping_validated || c->expected.pwm_channel<0) return 0;
    /* Disable the run output before changing the speed signal. */
    if (run_output(c,0)!=0) result=-1;
    c->dev->PWM.PWMduty[c->expected.pwm_channel]=0;
    if (PK_PWMUpdate(c->dev)!=PK_OK) result=-1;
    if (PK_PWMConfigurationGet(c->dev)!=PK_OK || c->dev->PWM.PWMduty[c->expected.pwm_channel]!=0) result=-1;
    c->spindle_rpm=0;
    c->spindle_direction=0;
    return result;
}
static int restore_axis_gating(context *c) {
    uint32_t axis;
    int result=0;
    /* Restoring ENABLED flags is allowed only with fresh STOPPED evidence.
       If communication is uncertain, leave the restrictive gating in place. */
    if(PK_PEv2_StatusGet(c->dev)!=PK_OK || c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED)
        return -1;
    if(!c->gating_changed_mask) return 0;
    for(axis=0;axis<c->gating_axes;axis++) if(c->gating_changed_mask&(1u<<axis)) {
        c->dev->PEv2.param1=(uint8_t)axis;
        c->dev->PEv2.AxesConfig[axis]=c->original_axis_config[axis];
        if(PK_PEv2_AxisConfigurationSet(c->dev)!=PK_OK ||
           PK_PEv2_AxisConfigurationGet(c->dev)!=PK_OK ||
           c->dev->PEv2.AxesConfig[axis]!=c->original_axis_config[axis]) {
            result=-1;
        } else c->gating_changed_mask&=~(1u<<axis);
    }
    return result;
}
#define STOP_REPLY_MS 99u /* After Stop's first command: a short wait (never exactly 100). */
static int stop_outputs(context *c) {
    int result=0; uint32_t saved_timeout;
    if (!c || !c->dev) return 0;
    /* Stop never waits long for a reply: on a dead link its several commands would otherwise
       each wait LINK_WAIT_MS. The controller's own watchdog stops motion regardless. */
    saved_timeout=c->dev->socketTimeout;
    /* Hard stop: do not represent this as a planned deceleration. */
    c->dev->PEv2.PulseEngineStateSetup=PK_PEState_peSTOPPED;
    c->dev->PEv2.LimitOverrideSetup=0;
    c->dev->PEv2.AxisEnabledMask=0;
    /* The STOP itself waits the full reply time: after a pause its reply comes back behind the
       late one. If it got through, the link is answering and the rest need only a short wait;
       if not, the rest must not each wait the full time on a dead link. */
    if (PK_PEv2_PulseEngineStateSet(c->dev)!=PK_OK) result=-1;
    if(c->dev->socketTimeout>STOP_REPLY_MS) c->dev->socketTimeout=STOP_REPLY_MS;
    if (spindle_off(c)!=0) result=-1;
    /* A cancelled capture must not remain armed for a later motion session.
       Action 1 clears probing state; it never starts or replays movement. */
    if(c->probe_capture_started && PK_PEv2_ProbingFinishSimple(c->dev)!=PK_OK) result=-1;
    c->probe_capture_started=0;
    if (PK_PEv2_BufferClear(c->dev)!=PK_OK) result=-1;
    if (restore_axis_gating(c)!=0) result=-1;
    c->armed=0; c->streaming=0; c->draining=0; c->buffer_end=0;
    c->held=0; c->hold_pending=0; c->hold_poll=0; c->trailing_zero_slots=0;
    c->reference_invalidated=1; c->stop_confirmed=(result==0);
    c->verified=0;
    c->first_jog_active=0; c->first_jog_submit=0;
    c->spindle_test_active=0;
    free(c->first_jog_frames); c->first_jog_frames=NULL;
    c->probe_active=0; c->probe_submit=0; c->probe_stopping=0;
    free(c->probe_frames); c->probe_frames=NULL;
    if(c->dev) c->dev->socketTimeout=saved_timeout;
    return result;
}
static int trip(context *c, int code, const char *message) {
    /* The first fault names the cause. A later, different failure on a connection stopped by the
       controller itself (PKC_FAULT) replaces it: a lost reply then puts the link in doubt, and
       Reset must not clear that without Disconnect and Connect. */
    if(!c->faulted || (c->fault_code==PKC_FAULT && code!=PKC_FAULT)) c->fault_code=code;
    c->faulted=1; c->verified=0;
    if(c->owns_outputs) c->reference_invalidated=1;
    if (c->owns_outputs) stop_outputs(c);
    return fail(c, code, message);
}
static uint32_t driver_faults(context *c,const pkc_expectation *e) {
    return e->fault_inputs_reviewed ?
        ((c->dev->PEv2.ErrorInputStatus^e->driver_error_active_low_mask)&e->driver_error_mask):0;
}
static uint32_t misc_faults(context *c,const pkc_expectation *e) {
    return e->fault_inputs_reviewed ?
        ((c->dev->PEv2.MiscInputStatus^e->misc_error_active_low_mask)&e->misc_error_mask):0;
}
static int fault_inputs(context *c,const pkc_expectation *e) {
    sPoKeysPEv2 *p=&c->dev->PEv2;
    uint32_t i;
    /* These two bytes are raw external input levels, not fault flags.
       No input is monitored without an explicitly reviewed map/polarity. */
    if (driver_faults(c,e) || misc_faults(c,e) || p->SoftLimitStatus)
        return 1;
    /* Raw limit signals only matter where the switch is enabled. */
    for (i=0;i<(uint32_t)(p->PulseEngineEnabled&15) && i<8;i++) {
        if (p->AxesState[i]==PK_PEAxisState_axERROR || p->AxesState[i]==PK_PEAxisState_axLIMIT) return 1;
        if ((p->AxesSwitchConfig[i]&PK_ASO_SWITCH_LIMIT_N) && (p->LimitStatusN&(1u<<i))) return 1;
        if ((p->AxesSwitchConfig[i]&PK_ASO_SWITCH_LIMIT_P) && (p->LimitStatusP&(1u<<i))) return 1;
    }
    return 0;
}
static int faults_for(context *c,const pkc_expectation *e) {
    return c->dev->PEv2.PulseEngineState>=100 || fault_inputs(c,e);
}
static int faults(context *c) {
    return faults_for(c,&c->expected);
}
static int runtime_configuration(context *c) {
    sPoKeysPEv2 *p=&c->dev->PEv2;
    if(c->armed && ((p->PulseEngineEnabled&15)!=c->expected.axes || !p->PulseEngineActivated ||
       (uint32_t)p->info.slotTiming*100!=c->expected.slot_us ||
       p->info.maxPulseFrequency<c->expected.max_pulses_per_slot ||
       p->PulseGeneratorType!=c->runtime_generator || p->info.bufferDepth!=c->runtime_capacity ||
       p->LimitOverride))
        return trip(c,PKC_CONFIG,"Controller motion format or limit override changed during the armed session");
    return 0;
}
static int idle_status_allowed(const context *c) {
    uint8_t state=c->dev->PEv2.PulseEngineState;
    /* A zeroed SDK structure is not evidence that the controller is stopped.
       An exhausted horizon is not proof that a queued segment drained either.
       Only a confirmed idle state may use the manufacturer's 100 ms deadline. */
    if(!c->status_known || c->faulted || c->streaming || c->draining || c->hold_pending ||
       c->first_jog_active || c->probe_active || c->spindle_test_active ||
       c->motion_ack_uncertain || c->buffer_end!=0)
        return 0;
    if(!c->armed)
        return state==PK_PEState_peSTOPPED || state==PK_PEState_peSTOP_LIMIT ||
               state==PK_PEState_peSTOP_EMERGENCY;
    return c->verified && c->owns_outputs && state==PK_PEState_peRUNNING;
}
/* How long to wait for the controller's reply, the Mach3 way. PoLabs' own library (used by the
   Mach3 and Mach4 plugins) keeps waiting about 1.1 s (100 ms reads, ten times) before it gives
   up on a reply. ContourCNC waits LINK_WAIT_MS for every status reply and every motion reply. If
   the controller's queue runs empty meanwhile, the machine simply pauses and continues when the
   reply arrives (motion is still never sent twice; TCP delivers each packet once). If no reply
   comes in time, or the controller's own 300 ms watchdog has stopped it, the job stops and the
   operator restarts it from the line. LINK_WAIT_MS is the default reply wait for every command,
   Stop and settings writes included. Only probing, the first test jog and the spindle test keep
   the strict STRICT_REPLY_MS: there, quick and certain news matters more than riding through. */
static int32_t pkc_first_jog_start_strict(void *ctx,const pkc_expectation *e,uint32_t size,
    const int32_t *counts,uint32_t frames,uint32_t axes,uint32_t axis,uint32_t saved_setup_reviewed,
    uint32_t pulse_limit,uint32_t frame_limit,uint32_t min_pulse_spacing);
static int32_t pkc_first_jog_step_strict(void *ctx);
static int32_t pkc_probe_start_signed_strict(void *ctx,const pkc_probe_mapping *m,uint32_t size,
                        const int32_t *counts,uint32_t frames,uint32_t axes,uint32_t max_pulses,
                        int32_t raw_z_direction);
static int32_t pkc_probe_step_strict(void *ctx,pkc_probe_result *out,uint32_t size);
static int32_t pkc_spindle_test_start_strict(void *ctx,const pkc_expectation *e,uint32_t size,
    uint32_t duration_ms,uint32_t operator_ready);
static int32_t pkc_spindle_test_step_strict(void *ctx);
#define LINK_WAIT_MS 1000u
#define LINK_WAIT_US (1000ull*LINK_WAIT_MS)
#define STRICT_REPLY_MS 20u
#define STATUS_WAIT_MS 100u     /* Initial read-only handshake. */
#define STATUS_TRIES 3          /* While still, a read may be asked again: */
#define PROBE_STATUS_MS 90u     /* Status while probing; never exactly 100 ms (idle handling). */

static uint32_t status_wait_ms(context *c,int initial_connection,int *tries) {
    *tries=1;
    if(c->dev->connectionType!=PK_DeviceType_NetworkDevice) return c->dev->socketTimeout;
    if(initial_connection) return STATUS_WAIT_MS;
    if(c->first_jog_active || c->spindle_test_active)
        return STRICT_REPLY_MS;
    /* 1.12.0: while the probe moves, a status read (read-only) may wait PROBE_STATUS_MS in
       total and be asked again after a quick failure, instead of one 20 ms try. Once, a single(
       )late status reply on a slow second touch dropped the connection. The firmware stops
       the probe on contact by itself; the bounds, the 500 ms stop deadline and the run-dry check
       are unchanged, and the budget stays below the probe queue (128 ms) and the controller's
       300 ms watchdog. Motion packets keep the strict limit and are never sent twice. */
    if(c->probe_active) { *tries=STATUS_TRIES; return PROBE_STATUS_MS; }
    if(c->strict_call)
        return STRICT_REPLY_MS;
    /* Still and nothing queued: a status read changes nothing, so it may be asked again; the
       tries together last about LINK_WAIT_MS. Not exactly 100 ms: the transport gives 100 ms
       status reads special idle handling. */
    if(idle_status_allowed(c)) *tries=STATUS_TRIES;
    return LINK_WAIT_MS;
}
static int read_status_request(context *c,int initial_connection) {
    uint32_t i, previous_timeout, status_timeout; int r, tries, attempt;
    if(c->first_jog_active && microseconds()>=c->first_jog_deadline)
        return trip(c,PKC_UNDERRUN,"First-jog deadline expired; disconnect before another test");
    /* A queue that ran empty is a pause, not a fault (see LINK_WAIT_MS). */
    previous_timeout=c->dev->socketTimeout;
    status_timeout=status_wait_ms(c,initial_connection,&tries);
    /* Initial connection is a read-only handshake: this context has never
       armed or owned outputs. Do not infer a known idle runtime state from it. */
    /* This is the SDK's response-select deadline, not SO_SNDTIMEO. Retries
       remain zero. Restore it before diagnostics, validation or STOP/OFF I/O. */
    c->dev->socketTimeout=status_timeout;
    /* A known-idle controller has nothing queued, and a status read changes nothing: ask
       again before declaring the connection uncertain. The transport drops each abandoned
       reply. Never more than one try while motion is queued, probing or testing. */
    {
        /* One reply wait of status_timeout in total. On TCP a stalled reply arrives in order, so
           another try cannot overtake it; a further try is made only while time remains, i.e.
           after a try that failed quickly. Never exactly 100 ms (special idle handling). */
        const ULONGLONG until=microseconds()+(ULONGLONG)status_timeout*1000u;
        for(attempt=0;attempt<tries;attempt++) {
            ULONGLONG now=microseconds();
            uint32_t left;
            if(attempt) {
                if(now+(ULONGLONG)STRICT_REPLY_MS*1000u>=until) break;
                c->read_retries++;
                left=(uint32_t)((until-now)/1000u);
                c->dev->socketTimeout=left==100u?99u:left;
            }
            r=PK_PEv2_StatusGet(c->dev);
            if(r==PK_OK) break;
        }
    }
    c->dev->socketTimeout=previous_timeout;
    if (r!=PK_OK) {
        char detail[768]="", message[1024];
#ifdef PKC_TRANSPORT_DIAGNOSTICS
        /* Capture before trip(): STOP/OFF cleanup can replace this thread's
           transport record. The getter reads memory only, never the device. */
        if(c->dev->connectionType==PK_DeviceType_NetworkDevice)
            PK_GetEthernetDiagnostic(c->dev,detail,sizeof(detail));
#endif
        snprintf(message,sizeof(message),"PoKeys status failed; connection state is uncertain (sdk=%d; status_ms=%u%s%s)",
            r,status_timeout,detail[0]?"; ":"",detail);
        return trip(c, PKC_TRANSFER, message);
    }
    c->status_known=1;
    if(c->spindle_test_active) {
        if(c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED ||
           c->dev->PEv2.AxisEnabledMask || faults(c) ||
           memcmp(c->spindle_test_positions,c->dev->PEv2.CurrentPosition,sizeof(c->spindle_test_positions)))
            return trip(c,PKC_STATE,"Spindle test lost its stationary, axes-disabled state");
        if(microseconds()>=c->spindle_test_deadline && stop_outputs(c)!=0)
            return trip(c,PKC_TRANSFER,"Spindle test OFF could not be confirmed; use physical E-stop");
    }
    if((r=runtime_configuration(c))!=0) return r;
    if (c->armed && (faults(c) || (c->dev->PEv2.PulseEngineState!=PK_PEState_peRUNNING &&
        !(c->probe_active && (c->dev->PEv2.PulseEngineState==PK_PEState_peHYBRIDPROBE_STOPPING ||
                             c->dev->PEv2.PulseEngineState==PK_PEState_peHYBRIDPROBE_COMPLETE)))))
        return trip(c, PKC_FAULT, "PoKeys reported a fault or left RUNNING; restart requires verification");
    if(c->probe_active) {
        /* Read the firmware state before the horizon check: contact can stop
           consumption legitimately before the host's next poll. */
        if(c->dev->PEv2.PulseEngineState==PK_PEState_peRUNNING && c->streaming && !c->draining &&
           microseconds()>=c->buffer_end)
            return trip(c,PKC_UNDERRUN,"Probe motion buffer may have run dry; approach cannot be replayed");
        if(microseconds()>=c->probe_deadline)
            return trip(c,PKC_UNDERRUN,"Bounded probing deadline expired");
        for(i=0;i<8;i++) {
            int32_t position=c->dev->PEv2.CurrentPosition[i];
            if((i!=2 && position!=c->probe_initial[i]) ||
               (i==2 && ((int64_t)c->probe_direction*((int64_t)position-c->probe_initial[2])<0 ||
                          (int64_t)c->probe_direction*((int64_t)position-c->probe_end_z)>0)))
                return trip(c,PKC_POSITION,"Probe counters left the declared Z approach bounds");
        }
    }
    if(c->held) for(i=0;i<c->expected.axes;i++)
        if(c->target[i]!=c->dev->PEv2.CurrentPosition[i])
            return trip(c,PKC_POSITION,"Controller counters changed while held; continuation is invalid");
    return 0;
}
static int read_status(context *c) { return read_status_request(c,0); }

/* Scope the disabled settings-read budget to one SDK request. Restore BEFORE
   error handling, which may issue STOP/OFF. Never enlarge writes or retries. */
static int configuration_read(context *c,int32_t (*request)(sPoKeysDevice *)) {
    uint32_t previous_timeout=c->dev->socketTimeout;
    int r;
    /* The default reply wait applies (LINK_WAIT_MS, or STRICT_REPLY_MS inside probing and the
       first jog); an idle settings read is no longer cut short to 100 ms. */
    r=request(c->dev);
    c->dev->socketTimeout=previous_timeout;
    return r;
}
static uint32_t hash_config(const pkc_config *p) {
    const unsigned char *bytes=(const unsigned char *)p;
    uint32_t h=2166136261u, i;
    for (i=0;i<(uint32_t)((const unsigned char *)&p->fingerprint-bytes);i++)
        h=(h^bytes[i])*16777619u;
    return h;
}
static int read_config(context *c, pkc_config *out) {
    sPoKeysDevice *d=c->dev;
    sPoKeysPEv2 *p=&d->PEv2;
    uint32_t i; int r;
    memset(out,0,sizeof(*out)); out->abi=PKC_ABI;
    if ((r=read_status(c))!=0) return r;
    if (d->DeviceData.DeviceType!=PK_DeviceID_PoKeys57CNC || d->info.iPinCount>55 || d->info.iPWMCount!=6)
        return fail(c, PKC_CONFIG, "This adapter supports the PoKeys57CNC with six PWM channels only");
    if (configuration_read(c,PK_PEv2_AdditionalParametersGet)!=PK_OK ||
        configuration_read(c,PK_FailsafeSettingsGet)!=PK_OK ||
        configuration_read(c,PK_PinConfigurationGet)!=PK_OK ||
        configuration_read(c,PK_PWMConfigurationGet)!=PK_OK ||
        configuration_read(c,PK_PEv2_ExternalOutputsGet)!=PK_OK)
        return trip(c,PKC_TRANSFER,"Unable to read the complete device configuration");
    out->axes=p->PulseEngineEnabled&15;
    if (out->axes<1 || out->axes>8) return fail(c,PKC_CONFIG,"Pulse engine axis count is not configured");
    out->generator=p->PulseGeneratorType; out->charge_pump=p->ChargePumpEnabled;
    out->emergency_pin=p->EmergencyInputPin; out->emergency_polarity=p->EmergencySwitchPolarity;
    out->enable_state_mask=p->AxisEnabledStatesMask;
    out->failsafe_ticks=d->failsafeSettings.bFailSafeEnabled;
    out->failsafe_peripherals=d->failsafeSettings.bFailSafePeripherals;
    out->pin_count=d->info.iPinCount; out->pwm_count=d->info.iPWMCount;
    out->pwm_period=d->PWM.PWMperiod;
    out->pwm_clock_hz=d->info.PWMinternalFrequency;
    out->pe_relay_outputs=p->ExternalRelayOutputs; out->pe_oc_outputs=p->ExternalOCOutputs;
    for (i=0;i<out->axes;i++) {
        p->param1=(uint8_t)i;
        if (configuration_read(c,PK_PEv2_AxisConfigurationGet)!=PK_OK) return trip(c,PKC_TRANSFER,"Axis configuration read failed");
        out->axis_config[i]=p->AxesConfig[i]; out->switch_config[i]=p->AxesSwitchConfig[i];
        out->signal_options[i]=p->AxisSignalOptions[i]; out->enable_pin[i]=p->AxisEnableOutputPins[i];
        out->enable_inverted[i]=(uint8_t)p->InvertAxisEnable[i]; out->home_pin[i]=p->PinHomeSwitch[i];
        out->limit_negative_pin[i]=p->PinLimitMSwitch[i]; out->limit_positive_pin[i]=p->PinLimitPSwitch[i];
        out->soft_min[i]=p->SoftLimitMinimum[i]; out->soft_max[i]=p->SoftLimitMaximum[i];
        out->max_speed[i]=p->MaxSpeed[i]; out->max_acceleration[i]=p->MaxAcceleration[i];
        out->max_deceleration[i]=p->MaxDecceleration[i];
    }
    for(i=0;i<out->pin_count;i++) out->pin_function[i]=d->Pins[i].PinFunction;
    for(i=0;i<6;i++) {
        out->pwm_enabled[i]=d->PWM.PWMenabledChannels[i];
        out->pwm_pin_number[i]=d->PWM.PWMpinIDs[i]; out->pwm_duty[i]=d->PWM.PWMduty[i];
        out->failsafe_pwm[i]=d->failsafeSettings.bFailSafePWM[i];
    }
    for(i=0;i<7;i++) out->failsafe_io[i]=d->failsafeSettings.bFailSafeIO[i];
    for(i=0;i<10;i++) out->failsafe_poextbus[i]=d->failsafeSettings.bFailSafePoExtBus[i];
    out->probe_filter=p->FilterProbeInput;
    out->fingerprint=hash_config(out);
    return 0;
}

uint32_t pkc_abi(void) { return PKC_ABI; }

static uint32_t hash_settings(const pkc_settings *s) {
    const unsigned char *b=(const unsigned char *)s;
    uint32_t h=2166136261u, i;
    for(i=0;i<(uint32_t)offsetof(pkc_settings,fingerprint);i++) h=(h^b[i])*16777619u;
    return h;
}
static int settings_idle(context *c,int fault_stopped_read) {
    int r;
    if((r=connected(c))!=0) return r;
    /* Reject from cached ownership state before doing ANY extra device I/O. */
    if(c->armed || c->streaming || c->draining || c->held || c->hold_pending ||
       c->first_jog_active || c->probe_active || c->spindle_test_active ||
       c->motion_ack_uncertain || c->buffer_end || c->spindle_rpm!=0)
        return fail(c,PKC_STATE,"Settings/idle inputs require disabled, stationary outputs");
    if((r=read_status(c))!=0) return r;
    if((c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED &&
        !(fault_stopped_read && (c->dev->PEv2.PulseEngineState==PK_PEState_peSTOP_LIMIT ||
                                c->dev->PEv2.PulseEngineState==PK_PEState_peSTOP_EMERGENCY))) ||
       c->dev->PEv2.AxisEnabledMask)
        return fail(c,PKC_STATE,"Controller must confirm STOPPED with all axes disabled");
    return 0;
}
int32_t pkc_get_backlash(void *ctx,pkc_backlash *out,uint32_t size) {
    context *c=(context *)ctx; uint32_t i; int r;
    if(!out || size!=sizeof(*out)) return fail(c,PKC_ARGUMENT,"Invalid backlash buffer");
    memset(out,0,sizeof(*out));
    if((r=settings_idle(c,1))!=0) return r;
    if(configuration_read(c,PK_PEv2_BacklashCompensationSettings_Get)!=PK_OK)
        return fail(c,PKC_TRANSFER,"Backlash settings read unavailable; compensation state is unknown");
    out->abi=PKC_ABI;
    out->enabled_raw=c->dev->PEv2.BacklashCompensationEnabled;
    out->max_speed_raw=c->dev->PEv2.BacklashCompensationMaxSpeed;
    for(i=0;i<8;i++) {
        out->half_width_pulses[i]=c->dev->PEv2.BacklashWidth[i];
        out->acceleration_pulses_ms2[i]=c->dev->PEv2.BacklashAcceleration[i];
        out->register_pulses[i]=c->dev->PEv2.BacklashRegister[i];
    }
    return 0;
}
int32_t pkc_get_settings(void *ctx,pkc_settings *out,uint32_t size) {
    context *c=(context *)ctx; sPoKeysDevice *d; uint32_t i,k; int r;
    static const ePK_AllPinCap caps[]={PK_AllPinCap_digitalInput,PK_AllPinCap_digitalOutput,
        PK_AllPinCap_analogInput,PK_AllPinCap_analogOutput,PK_AllPinCap_triggeredInput,
        PK_AllPinCap_digitalCounter};
    if(!out || size!=sizeof(*out)) return fail(c,PKC_ARGUMENT,"Invalid settings buffer");
    memset(out,0,sizeof(*out));
    if((r=settings_idle(c,1))!=0) return r;
    d=c->dev;
    if(d->info.iBasicEncoderCount>25) return fail(c,PKC_CONFIG,"Unsupported encoder array size");
    if((r=read_config(c,&out->core))!=0) return r;
    out->abi=PKC_ABI; out->schema=PKC_SETTINGS_SCHEMA; out->serial=d->DeviceData.SerialNumber;
    out->basic_encoders=d->info.iBasicEncoderCount; out->fast_encoders=d->info.iFastEncoders;
    out->ultra_encoders=d->info.iUltraFastEncoders; out->matrix_supported=d->info.iMatrixKeyboard;
    out->keyboard_mapping=d->info.iKeyMapping;
    out->matrix_triggered_mapping=d->info.iMatrixKeyboardTriggeredMapping;
    out->ponet_supported=d->info.iPoNET;
    /* No I2C scan or PoSTEP enable occurs. Presence has not been established. */
    out->postep_available=0;
    for(i=0;i<out->core.pin_count;i++) for(k=0;k<6;k++)
        if(PK_CheckPinCapability(d,i,caps[k])>0) out->pin_capabilities[i]|=2u<<k;
    for(i=0;i<out->core.axes;i++) {
        out->home_speed[i]=d->PEv2.HomingSpeed[i]; out->home_return_speed[i]=d->PEv2.HomingReturnSpeed[i];
        out->home_algorithm[i]=d->PEv2.HomingAlgorithm[i]; out->home_backoff[i]=d->PEv2.HomeBackOffDistance[i];
        out->filter_home[i]=d->PEv2.FilterHomeSwitch[i]; out->filter_negative[i]=d->PEv2.FilterLimitMSwitch[i];
        out->filter_positive[i]=d->PEv2.FilterLimitPSwitch[i]; out->mpg_encoder[i]=d->PEv2.MPGjogEncoder[i];
        out->mpg_divider[i]=d->PEv2.MPGjogDivider[i]; out->mpg_multiplier[i]=d->PEv2.MPGjogMultiplier[i];
    }
    if(out->basic_encoders) {
        if(!d->Encoders || configuration_read(c,PK_EncoderConfigurationGet)!=PK_OK)
            return fail(c,PKC_TRANSFER,"Encoder settings read failed");
        for(i=0;i<out->basic_encoders;i++) {
            out->encoder_options[i]=d->Encoders[i].encoderOptions;
            out->encoder_a[i]=d->Encoders[i].channelApin; out->encoder_b[i]=d->Encoders[i].channelBpin;
            out->encoder_a_key[i]=d->Encoders[i].dirAkeyCode; out->encoder_a_modifier[i]=d->Encoders[i].dirAkeyModifier;
            out->encoder_b_key[i]=d->Encoders[i].dirBkeyCode; out->encoder_b_modifier[i]=d->Encoders[i].dirBkeyModifier;
        }
        out->fast_configuration=d->FastEncodersConfiguration; out->fast_options=d->FastEncodersOptions;
        out->ultra_configuration=d->UltraFastEncoderConfiguration; out->ultra_options=d->UltraFastEncoderOptions;
        out->ultra_filter=d->UltraFastEncoderFilter;
    }
    if(out->matrix_supported) {
        if(configuration_read(c,PK_MatrixKBConfigurationGet)!=PK_OK) return fail(c,PKC_TRANSFER,"Matrix keyboard settings read failed");
        out->matrix_configuration=d->matrixKB.matrixKBconfiguration;
        out->matrix_rows=d->matrixKB.matrixKBheight; out->matrix_columns=d->matrixKB.matrixKBwidth;
        out->matrix_scan_decimation=d->matrixKB.matrixKBScanningDecimation;
        for(i=0;i<16;i++) out->matrix_row_pin[i]=d->matrixKB.matrixKBrowsPins[i];
        for(i=0;i<8;i++) out->matrix_column_pin[i]=d->matrixKB.matrixKBcolumnsPins[i];
        for(i=0;i<128;i++) {
            out->matrix_macro[i]=d->matrixKB.macroMappingOptions[i];
            out->matrix_key[i]=d->matrixKB.keyMappingKeyCode[i]; out->matrix_modifier[i]=d->matrixKB.keyMappingKeyModifier[i];
            out->matrix_triggered[i]=d->matrixKB.keyMappingTriggeredKey[i];
            out->matrix_key_up[i]=d->matrixKB.keyMappingKeyCodeUp[i]; out->matrix_modifier_up[i]=d->matrixKB.keyMappingKeyModifierUp[i];
        }
    }
    out->fingerprint=hash_settings(out);
    return 0;
}

/* Keep unsupported fields EXACTLY unchanged, including pulse format, active
   output levels, firmware MPG routing and fast-encoder modes. These are not a
   reconstructed complete SDK configuration or permission to assume hardware. */
static int validate_settings(context *c,const pkc_settings *before,const pkc_settings *after) {
    pkc_settings fixed=*after; uint32_t i, function;
    if(before->abi!=PKC_ABI || before->schema!=PKC_SETTINGS_SCHEMA ||
       before->fingerprint!=hash_settings(before) || before->core.fingerprint!=hash_config(&before->core) ||
       after->fingerprint!=hash_settings(after) || after->core.fingerprint!=hash_config(&after->core) ||
       before->core.axes<1 || before->core.axes>8 || before->core.pin_count>55 ||
       before->basic_encoders>25) return fail(c,PKC_ARGUMENT,"Invalid settings schema/fingerprint");
    if(before->core.emergency_pin!=after->core.emergency_pin)
        return fail(c,PKC_CONFIG,"E-stop selector uses firmware encoding; configure it with the official PoKeys utility");
#define ALLOW_CORE(name) memcpy(&fixed.core.name,&before->core.name,sizeof(fixed.core.name))
#define ALLOW(name) memcpy(&fixed.name,&before->name,sizeof(fixed.name))
    ALLOW_CORE(pin_function); ALLOW_CORE(axis_config); ALLOW_CORE(switch_config);
    ALLOW_CORE(signal_options); ALLOW_CORE(home_pin); ALLOW_CORE(limit_negative_pin); ALLOW_CORE(limit_positive_pin);
    ALLOW_CORE(enable_pin); ALLOW_CORE(enable_inverted); ALLOW_CORE(soft_min); ALLOW_CORE(soft_max);
    ALLOW_CORE(max_speed); ALLOW_CORE(max_acceleration); ALLOW_CORE(max_deceleration);
    ALLOW_CORE(probe_filter); ALLOW_CORE(emergency_polarity); ALLOW_CORE(fingerprint);
    ALLOW_CORE(failsafe_ticks); ALLOW_CORE(failsafe_peripherals); ALLOW_CORE(failsafe_io);
    ALLOW_CORE(failsafe_pwm); ALLOW_CORE(failsafe_poextbus);
    ALLOW(home_speed); ALLOW(home_return_speed); ALLOW(home_algorithm); ALLOW(home_backoff);
    ALLOW(filter_home); ALLOW(filter_negative); ALLOW(filter_positive);
    if(before->basic_encoders) {
        ALLOW(encoder_options); ALLOW(encoder_a); ALLOW(encoder_b);
        if(before->keyboard_mapping) {
            ALLOW(encoder_a_key); ALLOW(encoder_a_modifier); ALLOW(encoder_b_key); ALLOW(encoder_b_modifier);
        }
    }
    if(before->matrix_supported) {
        ALLOW(matrix_configuration); ALLOW(matrix_rows); ALLOW(matrix_columns); ALLOW(matrix_scan_decimation);
        ALLOW(matrix_row_pin); ALLOW(matrix_column_pin);
        if(before->keyboard_mapping) { ALLOW(matrix_macro); ALLOW(matrix_key); ALLOW(matrix_modifier); }
        if(before->matrix_triggered_mapping) { ALLOW(matrix_triggered); ALLOW(matrix_key_up); ALLOW(matrix_modifier_up); }
    }
    ALLOW(fingerprint);
#undef ALLOW
#undef ALLOW_CORE
    if(memcmp(&fixed,before,sizeof(fixed))) return fail(c,PKC_CONFIG,"An unsupported or identity/capability field was changed");
    for(i=0;i<55;i++) if(before->core.pin_function[i]!=after->core.pin_function[i]) {
        uint32_t channel;
        function=after->core.pin_function[i]&127u;
        if(i>=before->core.pin_count || after->core.pin_function[i]>255 ||
           (function && function!=2 && function!=8 && function!=32 && function!=64) ||
           (function && !(before->pin_capabilities[i]&function)) ||
           ((after->core.pin_function[i]&128u) && function!=2 && function!=32) ||
           (before->core.pin_function[i]&4u))
            return fail(c,PKC_CONFIG,"Pin function unsupported; output assignment requires separate commissioning");
        for(channel=0;channel<6;channel++) if(after->core.pwm_enabled[channel] && after->core.pwm_pin_number[channel]==i+1)
            return fail(c,PKC_CONFIG,"An enabled PWM pin cannot be reassigned");
    }
    for(i=0;i<8;i++) {
        if(i>=before->core.axes) {
#define SAME_AXIS(n) if(before->core.n[i]!=after->core.n[i]) return fail(c,PKC_CONFIG,"Unused axis changed")
            SAME_AXIS(axis_config); SAME_AXIS(switch_config); SAME_AXIS(signal_options); SAME_AXIS(home_pin);
            SAME_AXIS(limit_negative_pin); SAME_AXIS(limit_positive_pin); SAME_AXIS(enable_pin); SAME_AXIS(enable_inverted);
            SAME_AXIS(soft_min); SAME_AXIS(soft_max); SAME_AXIS(max_speed); SAME_AXIS(max_acceleration); SAME_AXIS(max_deceleration);
#undef SAME_AXIS
#define SAME_EXT(n) if(before->n[i]!=after->n[i]) return fail(c,PKC_CONFIG,"Unused homing slot changed")
            SAME_EXT(home_speed); SAME_EXT(home_return_speed); SAME_EXT(home_algorithm); SAME_EXT(home_backoff);
            SAME_EXT(filter_home); SAME_EXT(filter_negative); SAME_EXT(filter_positive);
#undef SAME_EXT
            continue;
        }
        if(((before->core.axis_config[i]^after->core.axis_config[i])&~(2u|16u)) ||
           after->core.switch_config[i]>255 || after->core.signal_options[i]>3 ||
           after->core.enable_inverted[i]>1 || after->core.enable_pin[i]>before->core.pin_count ||
           after->core.home_pin[i]>before->core.pin_count || after->core.limit_negative_pin[i]>before->core.pin_count ||
           after->core.limit_positive_pin[i]>before->core.pin_count ||
           after->home_speed[i]>100 || after->home_return_speed[i]>100 || after->home_algorithm[i]>255 ||
           after->filter_home[i]>255 || after->filter_negative[i]>255 || after->filter_positive[i]>255 ||
           !isfinite(after->core.max_speed[i]) || !isfinite(after->core.max_acceleration[i]) ||
           !isfinite(after->core.max_deceleration[i]) || after->core.max_speed[i]<0 ||
           after->core.max_speed[i]>125 || after->core.max_acceleration[i]<0 || after->core.max_deceleration[i]<0 ||
           after->core.soft_min[i]>after->core.soft_max[i])
            return fail(c,PKC_CONFIG,"Axis setting outside documented range or changed motion mode");
        {
            uint32_t pins[3]={after->core.home_pin[i],after->core.limit_negative_pin[i],after->core.limit_positive_pin[i]};
            uint32_t old[3]={before->core.home_pin[i],before->core.limit_negative_pin[i],before->core.limit_positive_pin[i]};
            uint32_t bits[3]={4,1,2}, k;
            for(k=0;k<3;k++) if(pins[k] && (after->core.switch_config[i]&bits[k]) &&
               (pins[k]!=old[k] || before->core.switch_config[i]!=after->core.switch_config[i] ||
                before->core.pin_function[pins[k]-1]!=after->core.pin_function[pins[k]-1]) &&
               (after->core.pin_function[pins[k]-1]&127u)!=2)
                return fail(c,PKC_CONFIG,"Home/limit switch requires a digital input pin");
            if(after->core.enable_pin[i] && after->core.enable_pin[i]!=before->core.enable_pin[i] &&
               (after->core.pin_function[after->core.enable_pin[i]-1]&127u)!=4)
                return fail(c,PKC_CONFIG,"Axis-enable output requires an existing digital output pin");
        }
    }
    if(after->core.emergency_pin>255 || after->core.emergency_polarity>1 || after->core.probe_filter>255)
        return fail(c,PKC_CONFIG,"Invalid emergency/probe input polarity or setting");
    if(after->core.emergency_pin==1 && after->core.pin_count>=52 &&
       after->core.pin_function[51]!=before->core.pin_function[51] &&
       (after->core.pin_function[51]&127u)!=2)
        return fail(c,PKC_CONFIG,"The default E-stop requires digital input pin 52");
    if(before->core.emergency_pin>1) {
#define ROUTE_CHANGED(n) (memcmp(&before->core.n,&after->core.n,sizeof(after->core.n))!=0)
#define EXTRA_CHANGED(n) (memcmp(&before->n,&after->n,sizeof(after->n))!=0)
        if(ROUTE_CHANGED(pin_function)||ROUTE_CHANGED(home_pin)||ROUTE_CHANGED(limit_negative_pin)||
           ROUTE_CHANGED(limit_positive_pin)||ROUTE_CHANGED(enable_pin)||ROUTE_CHANGED(switch_config)||
           EXTRA_CHANGED(encoder_options)||EXTRA_CHANGED(encoder_a)||EXTRA_CHANGED(encoder_b)||
           EXTRA_CHANGED(matrix_configuration)||EXTRA_CHANGED(matrix_rows)||EXTRA_CHANGED(matrix_columns)||
           EXTRA_CHANGED(matrix_row_pin)||EXTRA_CHANGED(matrix_column_pin))
            return fail(c,PKC_CONFIG,"Custom E-stop selector is not decoded here; review pin routing in the official PoKeys utility");
#undef ROUTE_CHANGED
#undef EXTRA_CHANGED
    }
    /* Do not weaken the established maximum 300 ms watchdog policy. */
    if((after->core.failsafe_ticks!=before->core.failsafe_ticks ||
        after->core.failsafe_peripherals!=before->core.failsafe_peripherals) &&
       (!after->core.failsafe_ticks || after->core.failsafe_ticks>3 || !(after->core.failsafe_peripherals&8u) ||
        after->core.failsafe_peripherals>15)) return fail(c,PKC_CONFIG,"Failsafe must retain pulse-engine STOP within 300 ms");
    for(i=0;i<7;i++) if(after->core.failsafe_io[i]>255) return fail(c,PKC_CONFIG,"Invalid digital failsafe byte");
    for(i=0;i<10;i++) if(after->core.failsafe_poextbus[i]>255) return fail(c,PKC_CONFIG,"Invalid PoExtBus failsafe byte");
    for(i=0;i<6;i++) if(after->core.failsafe_pwm[i]>100 ||
        (before->core.failsafe_pwm[i]!=after->core.failsafe_pwm[i] && after->core.failsafe_pwm[i]!=0))
        return fail(c,PKC_CONFIG,"Changed PWM failsafe must be OFF");
    for(i=0;i<25;i++) {
        if(after->encoder_options[i]>255 || (after->encoder_options[i]&8u) ||
           after->encoder_a[i]>255 || after->encoder_b[i]>255 ||
           after->encoder_a_key[i]>255 || after->encoder_b_key[i]>255 ||
           after->encoder_a_modifier[i]>255 || after->encoder_b_modifier[i]>255)
            return fail(c,PKC_CONFIG,"Invalid encoder setting");
        if(i>=before->basic_encoders && (after->encoder_options[i]!=before->encoder_options[i] ||
           after->encoder_a[i]!=before->encoder_a[i] || after->encoder_b[i]!=before->encoder_b[i] ||
           after->encoder_a_key[i]!=before->encoder_a_key[i] || after->encoder_b_key[i]!=before->encoder_b_key[i] ||
           after->encoder_a_modifier[i]!=before->encoder_a_modifier[i] || after->encoder_b_modifier[i]!=before->encoder_b_modifier[i]))
            return fail(c,PKC_CONFIG,"Unavailable encoder changed");
        if((after->encoder_options[i]&1u) && (after->encoder_a[i]>=before->core.pin_count ||
           after->encoder_b[i]>=before->core.pin_count || after->encoder_a[i]==after->encoder_b[i]))
            return fail(c,PKC_CONFIG,"Enabled encoder requires two distinct available pins");
        if(after->encoder_options[i]&1u) {
            uint32_t pins[2]={after->encoder_a[i],after->encoder_b[i]},k;
            for(k=0;k<2;k++) if((before->encoder_options[i]!=after->encoder_options[i] ||
                before->encoder_a[i]!=after->encoder_a[i] || before->encoder_b[i]!=after->encoder_b[i] ||
                before->core.pin_function[pins[k]]!=after->core.pin_function[pins[k]]) &&
                (!(after->pin_capabilities[pins[k]]&2u) || (after->core.pin_function[pins[k]]&127u)!=2))
                return fail(c,PKC_CONFIG,"Encoder channels must be configured as digital inputs");
        }
    }
    if(after->matrix_supported) {
        const int retained_dormant=!before->matrix_configuration && !after->matrix_configuration &&
            before->matrix_rows==after->matrix_rows && before->matrix_columns==after->matrix_columns;
        if(after->matrix_configuration>1 || after->matrix_scan_decimation>255 ||
           (!retained_dormant && (after->matrix_rows<1 || after->matrix_rows>16 ||
                                 after->matrix_columns<1 || after->matrix_columns>8)))
            return fail(c,PKC_CONFIG,"Invalid matrix keyboard dimensions");
    }
    for(i=0;i<16;i++) if(after->matrix_row_pin[i]>255 || (after->matrix_configuration &&
        i<after->matrix_rows && after->matrix_row_pin[i]>=before->core.pin_count))
        return fail(c,PKC_CONFIG,"Invalid matrix row pin");
    for(i=0;i<8;i++) if(after->matrix_column_pin[i]>255 || (after->matrix_configuration &&
        i<after->matrix_columns && after->matrix_column_pin[i]>=before->core.pin_count))
        return fail(c,PKC_CONFIG,"Invalid matrix column pin");
    for(i=0;i<128;i++) if(after->matrix_macro[i]>1 || after->matrix_triggered[i]>1 ||
        after->matrix_key[i]>255 || after->matrix_key_up[i]>255 || after->matrix_modifier[i]>255 ||
        after->matrix_modifier_up[i]>255) return fail(c,PKC_CONFIG,"Invalid matrix key mapping");
    {
        uint32_t owners[2][120]={{0}},side,j,k;
        for(side=0;side<2;side++) {
            const pkc_settings *s=side?after:before;
            for(j=0;j<s->core.axes;j++) {
                uint32_t f=s->core.switch_config[j];
                owners[side][j*4]=(f&4)?s->core.home_pin[j]:0;
                owners[side][j*4+1]=(f&1)?s->core.limit_negative_pin[j]:0;
                owners[side][j*4+2]=(f&2)?s->core.limit_positive_pin[j]:0;
                owners[side][j*4+3]=s->core.enable_pin[j];
                if((f&8) && owners[side][j*4]==owners[side][j*4+1]) owners[side][j*4]=0;
                if((f&16) && owners[side][j*4]==owners[side][j*4+2]) owners[side][j*4]=0;
            }
            owners[side][32]=s->core.emergency_pin==1?52u:0u;
            for(j=0;j<6;j++) if(s->core.pwm_enabled[j]) owners[side][33+j]=s->core.pwm_pin_number[j];
            for(j=0;j<s->basic_encoders;j++) if(s->encoder_options[j]&1) {
                owners[side][39+j*2]=s->encoder_a[j]+1;owners[side][40+j*2]=s->encoder_b[j]+1;
            }
            if(s->matrix_configuration) {
                for(j=0;j<s->matrix_rows && j<16;j++) owners[side][89+j]=s->matrix_row_pin[j]+1;
                for(j=0;j<s->matrix_columns && j<8;j++) owners[side][105+j]=s->matrix_column_pin[j]+1;
            }
        }
        for(j=0;j<120;j++) for(k=j+1;k<120;k++)
            if(owners[1][j] && owners[1][j]==owners[1][k] &&
               !(owners[0][j]==owners[1][j] && owners[0][k]==owners[1][k]))
                return fail(c,PKC_CONFIG,"New conflicting pin assignments require review");
    }
    return 0;
}

static int reset_input_clear(context *c,const pkc_config *cfg);
/* State 101 is what the firmware watchdog leaves behind when another host program
   disconnects, and what remains after a released E-stop. Reset (Prepare) clears it, but Reset
   is refused while the settings need review, and a settings write needs STOPPED: a deadlock.
   Before a real, operator-confirmed settings write, perform the same explicit outputs-OFF
   reset Prepare performs, under the same guards: watchdog protection on, no power in stop
   states, a verified inactive E-stop input (or none assigned), nothing enabled, counters
   unchanged. Never disable or override an input; a limit stop is never cleared here.
   Returns 0 when STOPPED (already, or after the reset). A PKC_STATE refusal means nothing at
   all was written. */
static int settings_stop_reset(context *c,const pkc_config *cfg) {
    sPoKeysPEv2 *p; int32_t positions[8]; int r, clear; char message[240];
    if((r=read_status(c))!=0) return r;
    p=&c->dev->PEv2;
    if(p->PulseEngineState==PK_PEState_peSTOPPED && !p->AxisEnabledMask) return 0;
    if(p->AxisEnabledMask || p->PulseEngineState!=PK_PEState_peSTOP_EMERGENCY) {
        snprintf(message,sizeof(message),p->PulseEngineState==PK_PEState_peSTOP_LIMIT ?
            "Controller is stopped on a limit switch (state %u). Clear the limit before changing settings. Nothing was changed" :
            "Controller must confirm STOPPED with all axes disabled before settings can change (state %u). Nothing was changed",
            (unsigned)p->PulseEngineState);
        return fail(c,PKC_STATE,message);
    }
    if(!cfg->failsafe_ticks || !(cfg->failsafe_peripherals&8) || (cfg->enable_state_mask&0x77))
        return fail(c,PKC_STATE,"Controller is in its emergency stop state (101) and cannot be reset from here: its watchdog is off or it powers outputs while stopped. Switch the controller off and on, then try again. Nothing was changed");
    clear=reset_input_clear(c,cfg);
    if(clear<0) return clear;
    if(clear!=1)
        return fail(c,PKC_STATE,"Controller is in its emergency stop state (101) and the E-stop input is active or cannot be checked. Release E-stop, then try again. Nothing was changed");
    memcpy(positions,p->CurrentPosition,sizeof(positions));
    p->PulseEngineStateSetup=PK_PEState_peSTOPPED; p->LimitOverrideSetup=0; p->AxisEnabledMask=0;
    if(PK_PEv2_PulseEngineStateSet(c->dev)!=PK_OK || PK_PEv2_StatusGet(c->dev)!=PK_OK)
        return fail(c,PKC_TRANSFER,"The controller did not confirm leaving its emergency stop state. No settings were written");
    if(p->PulseEngineState!=PK_PEState_peSTOPPED || p->AxisEnabledMask ||
       memcmp(positions,p->CurrentPosition,sizeof(positions)) || reset_input_clear(c,cfg)!=1)
        return fail(c,PKC_STATE,"The controller did not stay STOPPED after its emergency stop state was cleared; an input may be active. No settings were written");
    return 0;
}
int32_t pkc_apply_settings(void *ctx,const pkc_settings *before,const pkc_settings *after,
                          pkc_settings *readback,uint32_t size) {
    context *c=(context *)ctx; pkc_settings current; int32_t positions[8];
    sPoKeysDevice *d; uint32_t i; int r, changed=0;
    if(!before || !after || !readback || size!=sizeof(*before)) return fail(c,PKC_ARGUMENT,"Invalid settings request");
    c->probe_cfg_at=0; /* Pin functions may change below. */
    /* After a controller stop on this connection, Reset (or Disconnect and Connect) comes first;
       Reset checks that the settings are still those motion was enabled with. */
    if(c->faulted)
        return fail(c,PKC_STATE,"Press Reset, or Disconnect and Connect, after the controller stop before changing settings. Nothing was changed");
    if((r=validate_settings(c,before,after))!=0) return r;
    /* An unchanged review stays read-only after a watchdog/limit stop. Actual
       edits need STOPPED before their first write; a protected emergency is
       first cleared by the guarded outputs-OFF reset above. */
    if((r=settings_idle(c,1))!=0) return r;
    if((r=pkc_get_settings(c,&current,sizeof(current)))!=0) return r;
    if(memcmp(&current,before,sizeof(current))) return fail(c,PKC_CONFIG,"Controller settings changed since review; read again");
    if(!memcmp(before,after,sizeof(*before))) { *readback=current; return 0; }
    if((r=settings_stop_reset(c,&current.core))!=0) return r;
    if((r=settings_idle(c,0))!=0) return r;
    d=c->dev; memcpy(positions,d->PEv2.CurrentPosition,sizeof(positions));
    c->verified=0; /* No later Reset can reuse the old approval. */
#define CHANGED_CORE(n) (memcmp(&before->core.n,&after->core.n,sizeof(after->core.n))!=0)
#define CHANGED(n) (memcmp(&before->n,&after->n,sizeof(after->n))!=0)
#define WRITE(call) do { changed=1; if((call)!=PK_OK) goto partial; } while(0)
    if(CHANGED_CORE(emergency_polarity)) {
        /* Official 0x85/0x01 setup carries the polarity along with existing
           engine mode, chargepump, generator, buffer and enable-mask fields.
           Preserve those freshly read fields exactly. Never send RUNNING or
           change the separately encoded emergency-input selector here. */
        d->PEv2.EmergencySwitchPolarity=(uint8_t)after->core.emergency_polarity;
        WRITE(PK_PEv2_PulseEngineSetup(d));
    }
    if(CHANGED_CORE(pin_function)) {
        for(i=0;i<after->core.pin_count;i++) d->Pins[i].PinFunction=(uint8_t)after->core.pin_function[i];
        WRITE(PK_PinConfigurationSet(d));
    }
    for(i=0;i<after->core.axes;i++) {
        int axis_changed=before->core.probe_filter!=after->core.probe_filter;
        /* Explicit comparisons keep unrelated axis configuration untouched. */
#define A(n) if(before->core.n[i]!=after->core.n[i]) axis_changed=1
        A(axis_config); A(switch_config); A(signal_options); A(home_pin); A(limit_negative_pin); A(limit_positive_pin);
        A(enable_pin); A(enable_inverted); A(soft_min); A(soft_max); A(max_speed); A(max_acceleration); A(max_deceleration);
#undef A
#define A(n) if(before->n[i]!=after->n[i]) axis_changed=1
        A(home_speed); A(home_return_speed); A(home_algorithm); A(home_backoff); A(filter_home); A(filter_negative); A(filter_positive);
#undef A
        if(!axis_changed) continue;
        d->PEv2.param1=(uint8_t)i;
#define COPY_CORE(dst,src) d->PEv2.dst[i]=after->core.src[i]
        COPY_CORE(AxesConfig,axis_config); COPY_CORE(AxesSwitchConfig,switch_config); COPY_CORE(AxisSignalOptions,signal_options);
        COPY_CORE(PinHomeSwitch,home_pin); COPY_CORE(PinLimitMSwitch,limit_negative_pin); COPY_CORE(PinLimitPSwitch,limit_positive_pin);
        COPY_CORE(AxisEnableOutputPins,enable_pin); COPY_CORE(InvertAxisEnable,enable_inverted);
        COPY_CORE(SoftLimitMinimum,soft_min); COPY_CORE(SoftLimitMaximum,soft_max); COPY_CORE(MaxSpeed,max_speed);
        COPY_CORE(MaxAcceleration,max_acceleration); COPY_CORE(MaxDecceleration,max_deceleration);
#undef COPY_CORE
#define COPY_EXT(dst,src) d->PEv2.dst[i]=after->src[i]
        COPY_EXT(HomingSpeed,home_speed); COPY_EXT(HomingReturnSpeed,home_return_speed); COPY_EXT(HomingAlgorithm,home_algorithm);
        COPY_EXT(HomeBackOffDistance,home_backoff); COPY_EXT(FilterHomeSwitch,filter_home);
        COPY_EXT(FilterLimitMSwitch,filter_negative); COPY_EXT(FilterLimitPSwitch,filter_positive);
#undef COPY_EXT
        d->PEv2.FilterProbeInput=(uint8_t)after->core.probe_filter;
        WRITE(PK_PEv2_AxisConfigurationSet(d));
    }
    if(CHANGED_CORE(failsafe_ticks)||CHANGED_CORE(failsafe_peripherals)||CHANGED_CORE(failsafe_io)||
       CHANGED_CORE(failsafe_pwm)||CHANGED_CORE(failsafe_poextbus)) {
        d->failsafeSettings.bFailSafeEnabled=(uint8_t)after->core.failsafe_ticks;
        d->failsafeSettings.bFailSafePeripherals=(uint8_t)after->core.failsafe_peripherals;
        for(i=0;i<7;i++) d->failsafeSettings.bFailSafeIO[i]=(uint8_t)after->core.failsafe_io[i];
        for(i=0;i<6;i++) d->failsafeSettings.bFailSafePWM[i]=(uint8_t)after->core.failsafe_pwm[i];
        for(i=0;i<10;i++) d->failsafeSettings.bFailSafePoExtBus[i]=(uint8_t)after->core.failsafe_poextbus[i];
        WRITE(PK_FailsafeSettingsSet(d));
    }
    if(CHANGED(encoder_options)||CHANGED(encoder_a)||CHANGED(encoder_b)||CHANGED(encoder_a_key)||
       CHANGED(encoder_a_modifier)||CHANGED(encoder_b_key)||CHANGED(encoder_b_modifier)) {
        for(i=0;i<after->basic_encoders;i++) {
            d->Encoders[i].encoderOptions=(uint8_t)after->encoder_options[i];
            d->Encoders[i].channelApin=(uint8_t)after->encoder_a[i]; d->Encoders[i].channelBpin=(uint8_t)after->encoder_b[i];
            d->Encoders[i].dirAkeyCode=(uint8_t)after->encoder_a_key[i]; d->Encoders[i].dirAkeyModifier=(uint8_t)after->encoder_a_modifier[i];
            d->Encoders[i].dirBkeyCode=(uint8_t)after->encoder_b_key[i]; d->Encoders[i].dirBkeyModifier=(uint8_t)after->encoder_b_modifier[i];
        }
        WRITE(PK_EncoderConfigurationSet(d));
    }
    if(CHANGED(matrix_configuration)||CHANGED(matrix_rows)||CHANGED(matrix_columns)||CHANGED(matrix_scan_decimation)||
       CHANGED(matrix_row_pin)||CHANGED(matrix_column_pin)||CHANGED(matrix_macro)||CHANGED(matrix_key)||
       CHANGED(matrix_modifier)||CHANGED(matrix_triggered)||CHANGED(matrix_key_up)||CHANGED(matrix_modifier_up)) {
        d->matrixKB.matrixKBconfiguration=(uint8_t)after->matrix_configuration;
        d->matrixKB.matrixKBheight=(uint8_t)after->matrix_rows; d->matrixKB.matrixKBwidth=(uint8_t)after->matrix_columns;
        d->matrixKB.matrixKBScanningDecimation=(uint8_t)after->matrix_scan_decimation;
        for(i=0;i<16;i++) d->matrixKB.matrixKBrowsPins[i]=(uint8_t)after->matrix_row_pin[i];
        for(i=0;i<8;i++) d->matrixKB.matrixKBcolumnsPins[i]=(uint8_t)after->matrix_column_pin[i];
        for(i=0;i<128;i++) {
            d->matrixKB.macroMappingOptions[i]=(uint8_t)after->matrix_macro[i];
            d->matrixKB.keyMappingKeyCode[i]=(uint8_t)after->matrix_key[i]; d->matrixKB.keyMappingKeyModifier[i]=(uint8_t)after->matrix_modifier[i];
            d->matrixKB.keyMappingTriggeredKey[i]=(uint8_t)after->matrix_triggered[i];
            d->matrixKB.keyMappingKeyCodeUp[i]=(uint8_t)after->matrix_key_up[i]; d->matrixKB.keyMappingKeyModifierUp[i]=(uint8_t)after->matrix_modifier_up[i];
        }
        WRITE(PK_MatrixKBConfigurationSet(d));
    }
#undef WRITE
#undef CHANGED
#undef CHANGED_CORE
    if((r=pkc_get_settings(c,readback,size))!=0) goto partial;
    if((r=settings_idle(c,0))!=0) goto partial;
    if(memcmp(readback,after,sizeof(*after)) || memcmp(positions,d->PEv2.CurrentPosition,sizeof(positions))) goto partial;
    return 0;
partial:
    /* No automatic rollback/retry: an unacknowledged configuration write may
       already have applied. Retain disabled state and require a fresh review. */
    c->verified=0; c->faulted=1; c->fault_code=PKC_CONFIG;
    memset(readback,0,sizeof(*readback));
    return fail(c,PKC_CONFIG,changed?"Settings may be partially applied; disabled. Disconnect/reconnect and read settings before review or Reset."
                                    :"Settings could not be applied");
}

int32_t pkc_get_idle_inputs(void *ctx,pkc_idle_inputs *out,uint32_t size) {
    context *c=(context *)ctx; uint32_t i; int r;
    if(!out || size!=sizeof(*out)) return fail(c,PKC_ARGUMENT,"Invalid idle input buffer");
    memset(out,0,sizeof(*out));
    if((r=settings_idle(c,1))!=0) return r;
    if(c->dev->info.iPinCount>55 || PK_PEv2_AdditionalParametersGet(c->dev)!=PK_OK ||
       PK_PinConfigurationGet(c->dev)!=PK_OK || PK_DigitalIOGet(c->dev)!=PK_OK)
        return fail(c,PKC_TRANSFER,"Idle digital inputs could not be read");
    out->abi=PKC_ABI; out->pin_count=c->dev->info.iPinCount;
    for(i=0;i<out->pin_count;i++) {
        out->pin_value[i]=c->dev->Pins[i].DigitalValueGet;
        out->pin_function[i]=c->dev->Pins[i].PinFunction;
    }
    out->home=c->dev->PEv2.HomeStatus; out->limit_negative=c->dev->PEv2.LimitStatusN;
    out->limit_positive=c->dev->PEv2.LimitStatusP; out->soft_limits=c->dev->PEv2.SoftLimitStatus;
    out->driver_errors_raw=c->dev->PEv2.ErrorInputStatus; out->misc_inputs_raw=c->dev->PEv2.MiscInputStatus;
    out->probe_status=c->dev->PEv2.ProbeStatus; out->probe_input=c->dev->PEv2.ProbeInput;
    out->probe_polarity=c->dev->PEv2.ProbeInputPolarity; out->probe_filter=c->dev->PEv2.FilterProbeInput;
    out->emergency_pin=c->dev->PEv2.EmergencyInputPin; out->emergency_polarity=c->dev->PEv2.EmergencySwitchPolarity;
    out->engine_state=c->dev->PEv2.PulseEngineState;
    for(i=0;i<8;i++) { out->positions[i]=c->dev->PEv2.CurrentPosition[i]; out->axis_states[i]=c->dev->PEv2.AxesState[i]; }
    return 0;
}
void *pkc_create(void) { return calloc(1,sizeof(context)); }
const char *pkc_error(void *ctx) { context *c=(context *)ctx; return c?c->error:"Invalid PoKeys context"; }
int32_t pkc_discover(pkc_discovered *out,uint32_t capacity,uint32_t timeout_ms) {
    sPoKeysNetworkDeviceSummary found[PKC_MAX_DEVICES];
    int32_t n,i;
    if (!out || capacity<PKC_MAX_DEVICES || timeout_ms<10 || timeout_ms>5000) return PKC_ARGUMENT;
    memset(found,0,sizeof(found));
    n=PK_EnumerateNetworkDevices(found,timeout_ms);
    if(n<0 || n>PKC_MAX_DEVICES) return PKC_TRANSFER;
    for(i=0;i<n;i++) {
        out[i].serial=found[i].SerialNumber; memcpy(out[i].ip,found[i].IPaddress,4);
        out[i].firmware_major=found[i].FirmwareVersionMajor;
        out[i].firmware_minor=found[i].FirmwareVersionMinor;
        out[i].dhcp=found[i].DHCP; out[i].hardware_type=found[i].HWtype;
    }
    return n;
}
static int after_connect(context *c,uint32_t serial) {
    int r;
    if(!c->dev) return fail(c,PKC_NOT_CONNECTED,"PoKeys connection failed");
    PK_SetEthernetRetryCountAndTimeout(c->dev,0,0,LINK_WAIT_MS);
    if (c->dev->DeviceData.SerialNumber!=serial || !serial) {
        PK_DisconnectDevice(c->dev); c->dev=NULL;
        return fail(c,PKC_CONFIG,"Connected controller serial number does not match the selected device");
    }
    c->verified=0; c->armed=0; c->faulted=0; c->owns_outputs=0; c->status_known=0;
    c->streaming=0; c->buffer_end=0; memset(&c->expected,0,sizeof(c->expected));
    c->gating_changed_mask=0; c->gating_axes=0; c->reference_known=0;
    c->expected.pwm_channel=-1;
    c->expected.enable_pe_output=-1; c->output_mapping_validated=0;
    c->first_jog_active=0; c->first_jog_used=0; c->first_jog_submit=0;
    c->spindle_test_active=0; c->spindle_test_used=0;
    c->held=0; c->hold_pending=0; c->hold_poll=0; c->draining=0;
    c->probe_active=0; c->probe_submit=0; c->probe_capture_started=0; c->probe_stopping=0;
    memset(&c->probe_result,0,sizeof(c->probe_result));
    c->fault_code=0; c->reference_invalidated=0; c->stop_confirmed=0; c->motion_ack_uncertain=0;
    c->trailing_zero_slots=0; c->last_requested_slots=0; c->last_accepted_slots=0;
    c->accepted_slots=0; c->submitted_batches=0; c->last_transfer_us=0; c->max_transfer_us=0;
    c->read_retries=0; c->probe_cfg_at=0;
    memset(c->target,0,sizeof(c->target));
    r=read_status_request(c,1);
    if(r!=0) { PK_DisconnectDevice(c->dev); c->dev=NULL; }
    return r;
}
int32_t pkc_connect_ethernet(void *ctx,const uint8_t ip[4],uint32_t serial) {
    context *c=(context *)ctx; sPoKeysNetworkDeviceSummary d;
    if(!c || !ip || !serial) return PKC_ARGUMENT;
    if(c->dev) return fail(c,PKC_STATE,"Disconnect before selecting a different controller");
    memset(&d,0,sizeof(d)); memcpy(d.IPaddress,ip,4); d.useUDP=0;
    c->dev=PK_ConnectToNetworkDevice(&d);
#ifdef PKC_TRANSPORT_DIAGNOSTICS
    if(!c->dev) {
        char detail[192]="";
        if(PK_GetEthernetConnectionDiagnostic(detail,sizeof(detail)))
            return fail(c,PKC_NOT_CONNECTED,detail);
    }
#endif
    return after_connect(c,serial);
}
int32_t pkc_connect_usb(void *ctx,uint32_t serial) {
    context *c=(context *)ctx;
    if(!c || !serial) return PKC_ARGUMENT;
    if(c->dev) return fail(c,PKC_STATE,"Disconnect before selecting a different controller");
    c->dev=PK_ConnectToDeviceWSerial(serial,0); /* USB only, no network fallback. */
    return after_connect(c,serial);
}
int32_t pkc_get_identity(void *ctx,pkc_identity *out,uint32_t size) {
    context *c=(context *)ctx;
    if(!out || size!=sizeof(*out)) return fail(c,PKC_ARGUMENT,"Identity structure size mismatch");
    memset(out,0,sizeof(*out));out->abi=PKC_ABI;
    if(connected(c)) return PKC_NOT_CONNECTED;
    out->serial=c->dev->DeviceData.SerialNumber;
    out->device_type=c->dev->DeviceData.DeviceType;
    out->firmware_major=c->dev->DeviceData.FirmwareVersionMajor;
    out->firmware_minor=c->dev->DeviceData.FirmwareVersionMinor;
    out->secondary_firmware_major=c->dev->DeviceData.SecondaryFirmwareVersionMajor;
    out->secondary_firmware_minor=c->dev->DeviceData.SecondaryFirmwareVersionMinor;
    out->hardware_type=c->dev->DeviceData.HWtype;
    out->firmware_type=c->dev->DeviceData.FWtype;
    out->product_id=c->dev->DeviceData.ProductID;
    out->bootloader=c->dev->DeviceData.deviceIsBootloader;
    return PKC_OK;
}
int32_t pkc_get_status(void *ctx,pkc_status *out,uint32_t size) {
    context *c=(context *)ctx; sPoKeysPEv2 *p; uint32_t i; int r;
    if(!out || size!=sizeof(*out)) return PKC_ARGUMENT;
    memset(out,0,sizeof(*out)); out->abi=PKC_ABI;
    if(connected(c)) return PKC_NOT_CONNECTED;
    r=read_status(c); p=&c->dev->PEv2;
    out->serial=c->dev->DeviceData.SerialNumber; out->device_type=c->dev->DeviceData.DeviceType;
    out->connected=1; out->verified=c->verified; out->armed=c->armed; out->faulted=c->faulted;
    out->engine_state=p->PulseEngineState; out->activated=p->PulseEngineActivated;
    out->axes=p->PulseEngineEnabled&15; out->limit_positive=p->LimitStatusP;
    out->limit_negative=p->LimitStatusN; out->soft_limits=p->SoftLimitStatus;
    out->errors=p->ErrorInputStatus; out->home=p->HomeStatus; out->axis_enabled_mask=p->AxisEnabledMask;
    out->slot_timing_raw=p->info.slotTiming; out->max_frequency_raw=p->info.maxPulseFrequency;
    out->buffer_depth_raw=p->info.bufferDepth;
    for(i=0;i<8;i++) { out->positions[i]=p->CurrentPosition[i]; out->axis_states[i]=p->AxesState[i]; }
    out->pending_motion=c->buffer_end>microseconds(); out->streaming=c->streaming;
    out->max_batch=out->axes ? ((c->dev->connectionType==PK_DeviceType_NetworkDevice?448:56)/(2*out->axes)):0;
    out->driver_errors_raw=p->ErrorInputStatus; out->misc_inputs_raw=p->MiscInputStatus;
    out->driver_faults=driver_faults(c,&c->expected); out->misc_faults=misc_faults(c,&c->expected);
    out->fault_inputs_reviewed=c->expected.fault_inputs_reviewed;
    out->first_jog_active=c->first_jog_active; out->first_jog_used=c->first_jog_used;
    out->held=c->held; out->hold_pending=c->hold_pending;
    out->probe_active=c->probe_active;
    return r;
}
int32_t pkc_get_diagnostics(void *ctx,pkc_diagnostics *out,uint32_t size) {
    context *c=(context *)ctx; uint32_t i; ULONGLONG now;
    if(!c || !out || size!=sizeof(*out)) return PKC_ARGUMENT;
    memset(out,0,sizeof(*out)); out->abi=PKC_ABI;
    out->connected=c->dev!=NULL; out->armed=c->armed; out->faulted=c->faulted;
    out->held=c->held; out->hold_pending=c->hold_pending; out->fault_code=c->fault_code;
    if(c->dev) {
        out->buffer_capacity_slots=c->dev->PEv2.info.bufferDepth;
        out->slot_us=(uint32_t)c->dev->PEv2.info.slotTiming*100;
        for(i=0;i<8;i++) out->last_positions[i]=c->dev->PEv2.CurrentPosition[i];
    }
    out->queue_occupancy_known=0;
    out->accepted_slots=c->accepted_slots; out->submitted_batches=c->submitted_batches;
    now=microseconds(); out->motion_horizon_us=c->buffer_end>now?c->buffer_end-now:0;
    out->last_transfer_us=c->last_transfer_us; out->max_transfer_us=c->max_transfer_us;
    out->read_retries=c->read_retries;
    out->last_requested_slots=c->last_requested_slots; out->last_accepted_slots=c->last_accepted_slots;
    out->trailing_zero_slots=c->trailing_zero_slots;
    out->continuation_valid=c->armed && c->verified && !c->faulted;
    out->reference_invalidated=c->reference_invalidated;
    out->stop_confirmed=c->stop_confirmed; out->motion_ack_uncertain=c->motion_ack_uncertain;
    for(i=0;i<8;i++) out->target_positions[i]=(int32_t)c->target[i];
    return 0;
}
int32_t pkc_get_config(void *ctx,pkc_config *out,uint32_t size) {
    context *c=(context *)ctx;
    if(!out || size!=sizeof(*out)) return PKC_ARGUMENT;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(c->armed) return fail(c,PKC_STATE,"Disarm before reading the complete configuration");
    return read_config(c,out);
}
/* purpose: 0 normal commissioning, 1 OFF/protection preparation, 2 bounded first jog. */
/* PoKeys protocol 0x85/0x06: 0=disabled, 1=default, 10+=pin ID.
   For the supported PoKeys57CNC, the default is physical pin 52. Read it
   without changing its mode/polarity. Other mappings remain unverified here.
   NC is active HIGH; EmergencySwitchPolarity inverts that interpretation. */
static int reset_input_clear(context *c,const pkc_config *cfg) {
    uint8_t raw=0;
    if(!cfg->emergency_pin) return 1;
    if(cfg->emergency_pin!=1 || cfg->pin_count<52 || cfg->emergency_polarity>1 ||
       cfg->pin_function[51]!=PK_PinCap_digitalInput)
        return 0;
    if(PK_DigitalIOGetSingle(c->dev,51,&raw)!=PK_OK || raw>1)
        return fail(c,PKC_TRANSFER,"Unable to read the default E-stop input before reset");
    return (raw^(uint8_t)cfg->emergency_polarity)==0;
}
static int verification_state_error(context *c,const pkc_expectation *e) {
    sPoKeysPEv2 *p=&c->dev->PEv2;
    uint32_t i,axis_faults=0,limits_n=0,limits_p=0;
    char message[512];
    /* Explain the existing rejection using the status already read. State
       101 does not distinguish a communication timeout from an E-stop input;
       verification must never clear it or perform additional output I/O. */
    for(i=0;i<(uint32_t)(p->PulseEngineEnabled&15) && i<8;i++) {
        if(p->AxesState[i]==PK_PEAxisState_axERROR || p->AxesState[i]==PK_PEAxisState_axLIMIT)
            axis_faults|=1u<<i;
        if((p->AxesSwitchConfig[i]&PK_ASO_SWITCH_LIMIT_N) && (p->LimitStatusN&(1u<<i))) limits_n|=1u<<i;
        if((p->AxesSwitchConfig[i]&PK_ASO_SWITCH_LIMIT_P) && (p->LimitStatusP&(1u<<i))) limits_p|=1u<<i;
    }
    snprintf(message,sizeof(message),
        "%s (engine_state=%u; axis_faults=0x%02x; limits_n=0x%02x; limits_p=0x%02x; soft_limits=0x%02x; "
        "driver_faults=0x%02x; misc_faults=0x%02x; driver_raw=0x%02x; misc_raw=0x%02x)",
        p->PulseEngineState==PK_PEState_peSTOP_EMERGENCY ?
            "Controller emergency state 101 requires an explicit outputs-OFF Prepare/reset after clearing active faults; verification did not reset it" :
            "Controller must be stopped and free of faults before verification",
        (uint32_t)p->PulseEngineState,axis_faults,limits_n,limits_p,(uint32_t)p->SoftLimitStatus,
        driver_faults(c,e),misc_faults(c,e),(uint32_t)p->ErrorInputStatus,(uint32_t)p->MiscInputStatus);
    return fail(c,PKC_STATE,message);
}
static int validate_expected(context *c,const pkc_expectation *e,const pkc_config *view,int prepare) {
    pkc_config cfg=*view;
    uint32_t i,p,period;
    if(e->fault_inputs_reviewed!=1 || (e->driver_error_mask&~PKC_CONTROLLED_AXES_MASK) ||
       (e->driver_error_active_low_mask&~e->driver_error_mask) ||
       (e->misc_error_mask&~128u) || (e->misc_error_active_low_mask&~e->misc_error_mask))
        return fail(c,PKC_CONFIG,"External fault input mapping and polarity must be explicitly reviewed");
    if(!prepare && (!e->physical_estop_verified || !e->direction_and_scale_verified))
        return fail(c,PKC_CONFIG,"Physical E-stop, axis direction and calibration have not been commissioned");
    if(e->serial!=c->dev->DeviceData.SerialNumber || cfg.fingerprint!=e->fingerprint || cfg.axes!=e->axes)
        return fail(c,PKC_CONFIG,"Configuration changed or belongs to a different controller");
    if(e->axes<3 || e->axes>8 || !e->controlled_axes_mask || (e->controlled_axes_mask&~PKC_CONTROLLED_AXES_MASK))
        return fail(c,PKC_CONFIG,"Select at least one XYZ motor (mask 1-7) in 3 to 8 configured slots");
    if(e->slot_us!=1000 || !e->max_pulses_per_slot || e->max_pulses_per_slot>125)
        return fail(c,PKC_CONFIG,"Only documented 1 ms slots with at most 125 pulses per axis are supported");
    if(c->dev->PEv2.info.slotTiming!=10 || !c->dev->PEv2.PulseEngineActivated ||
       c->dev->PEv2.info.maxPulseFrequency<e->max_pulses_per_slot ||
       !c->dev->PEv2.info.bufferDepth || c->dev->PEv2.info.bufferDepth>128 ||
       (cfg.generator&0x40) || (cfg.generator&15)==1)
        return fail(c,PKC_CONFIG,"Device timing, pulse generator or buffer capacity is not supported by this adapter");
    if(prepare!=1 && (!cfg.failsafe_ticks || cfg.failsafe_ticks>5 || !(cfg.failsafe_peripherals&8)))
        return fail(c,PKC_CONFIG,"Device pulse-engine failsafe must be enabled with a timeout of at most 500 ms");
    if(prepare==1) {
        /* State 101 does not identify its cause. An explicit outputs-OFF reset
           is permitted only with watchdog protection and a verified inactive
           input (or no assigned input). Never disable or override an input. */
        int recovery=c->dev->PEv2.PulseEngineState==PK_PEState_peSTOP_EMERGENCY &&
            cfg.failsafe_ticks && (cfg.failsafe_peripherals&8);
        if(recovery) {
            int clear=reset_input_clear(c,&cfg);
            if(clear<0) return clear;
            recovery=clear;
        }
        if((c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED && !recovery) || fault_inputs(c,e))
            return fail(c,PKC_STATE,"Prepare requires STOPPED, or a protected emergency with an inactive verified E-stop input and no active faults");
        if(cfg.enable_state_mask&0x77)
            return fail(c,PKC_CONFIG,"Prepare cannot reset a controller with power or charge pump enabled in stop/error states");
    } else if(c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED || faults_for(c,e))
        return verification_state_error(c,e);
    for(i=0;i<cfg.axes;i++) {
        if((e->controlled_axes_mask&(1u<<i)) &&
           (!(cfg.axis_config[i]&PK_AC_ENABLED) || (cfg.axis_config[i]&PK_AC_FAST_OUTPUT)))
            return fail(c,PKC_CONFIG,"A selected XYZ motor is disabled or assigned as a fast output; review its motor mapping");
        /* The host owns the XYZ planner during this session. A power-up or
           another application may leave the firmware's internal planner on.
           Prepare switches only these mode bits, while STOPPED with outputs
           disabled. Verification/arm must still reject an unprepared mode. */
        if(prepare!=1 && (e->controlled_axes_mask&(1u<<i)) &&
           (cfg.axis_config[i]&(PK_AC_INTERNAL_PLANNER|PK_AC_POSITION_MODE)))
            return fail(c,PKC_CONFIG,"XYZ buffered-motion setup was not completed; reconnect and press Reset");
        if(!(e->controlled_axes_mask&(1u<<i)) && (cfg.axis_config[i]&PK_AC_ENABLED) &&
           !(cfg.axis_config[i]&PK_AC_ENABLED_MASKED) && (cfg.enable_state_mask&7))
            return fail(c,PKC_CONFIG,"Unused unmasked axes must not have power enabled in stop/error states");
    }
    if(e->pwm_channel>=0) {
        p=e->enable_pin;
        if(e->pwm_channel>=6 || e->enable_pe_output < -1 || e->enable_pe_output>7 ||
           (e->enable_pe_output>=0 ? p!=0 : (!p || p>cfg.pin_count)) ||
           e->direction_pin>cfg.pin_count || (p && e->direction_pin==p) || e->enable_active_high>1 || e->cw_level>1 ||
           !(e->spindle_max_rpm>0) || !isfinite(e->spindle_max_rpm) ||
           e->pwm_frequency_hz!=20000 || !cfg.pwm_clock_hz || cfg.pwm_clock_hz%e->pwm_frequency_hz ||
           cfg.pwm_pin_number[e->pwm_channel]!=e->pwm_pin_number ||
           p==e->pwm_pin_number || e->direction_pin==e->pwm_pin_number ||
           (p && cfg.pin_function[p-1]!=PK_PinCap_digitalOutput) ||
           (e->direction_pin && cfg.pin_function[e->direction_pin-1]!=PK_PinCap_digitalOutput))
            return fail(c,PKC_CONFIG,"Spindle pins/PWM, exclusive run mapping and speed range are invalid");
        period=cfg.pwm_clock_hz/e->pwm_frequency_hz;
        if(prepare==1) {
            for(i=0;i<6;i++) if(i!=(uint32_t)e->pwm_channel && cfg.pwm_enabled[i]) {
                if(cfg.pwm_period!=period)
                    return fail(c,PKC_CONFIG,"Shared PWM period conflicts with another enabled channel");
                if(!(cfg.failsafe_peripherals&4))
                    return fail(c,PKC_CONFIG,"Other enabled PWM channels need reviewed failsafe targets first");
            }
            if((p || e->direction_pin) && !(cfg.failsafe_peripherals&1))
                for(i=0;i<cfg.pin_count;i++) if(cfg.pin_function[i]==PK_PinCap_digitalOutput &&
                    i+1!=p && i+1!=e->direction_pin && i+1!=e->pwm_pin_number)
                    return fail(c,PKC_CONFIG,"Other digital outputs need reviewed failsafe targets first");
        } else {
            uint8_t value=0;
            if((prepare==0 && !e->spindle_verified) || !cfg.pwm_enabled[e->pwm_channel] || cfg.pwm_period!=period)
                return fail(c,PKC_CONFIG,"Spindle operation and PWM frequency have not been verified");
            if(prepare==0 && e->enable_pe_output>=0 && !e->pe_output_failsafe_verified)
                return fail(c,PKC_CONFIG,"Dedicated relay/output watchdog fail-off has not been physically verified");
            if(!(cfg.failsafe_peripherals&4) || cfg.failsafe_pwm[e->pwm_channel]!=0 ||
               ((p || e->direction_pin) && !(cfg.failsafe_peripherals&1)) ||
               (p && (((cfg.failsafe_io[(p-1)/8]>>((p-1)%8))&1)!=(uint32_t)!e->enable_active_high)))
                return fail(c,PKC_CONFIG,"Spindle PWM/run output failsafe must be configured to stop the spindle");
            if(cfg.pwm_duty[e->pwm_channel]!=0)
                return fail(c,PKC_STATE,"Spindle PWM must be off before arming");
            if(p) {
                if(PK_DigitalIOGetSingle(c->dev,(uint8_t)(p-1),&value)!=PK_OK)
                    return trip(c,PKC_TRANSFER,"Cannot read the spindle run output");
            } else value=(uint8_t)((cfg.pe_oc_outputs>>e->enable_pe_output)&1);
            if(value!=(uint8_t)!e->enable_active_high)
                return fail(c,PKC_STATE,"Spindle run output must be off before arming");
        }
    } else if(e->pwm_channel!=-1 || e->enable_pe_output!=-1 || e->enable_pin || e->direction_pin ||
              e->pwm_pin_number || e->spindle_verified || e->pe_output_failsafe_verified) {
        return fail(c,PKC_CONFIG,"Incomplete spindle mapping");
    }
    return 0;
}
int32_t pkc_verify(void *ctx,const pkc_expectation *e,uint32_t size) {
    context *c=(context *)ctx; pkc_config cfg; int r;
    if(!e || size!=sizeof(*e) || e->abi!=PKC_ABI) return PKC_ARGUMENT;
    if(connected(c)) return PKC_NOT_CONNECTED;
    c->verified=0;
    if(c->faulted || c->armed || c->first_jog_used || c->spindle_test_used)
        return fail(c,PKC_STATE,"Disconnect after faults/first-jog tests, or disarm before verification");
    if((r=read_config(c,&cfg))!=0 || (r=validate_expected(c,e,&cfg,0))!=0) return r;
    c->expected=*e; c->output_mapping_validated=e->pwm_channel>=0;
    c->reference_config=cfg; c->reference_known=1;
    c->verified=1; c->error[0]=0;
    return 0;
}
static int same_failsafe(const sPoKeysFailsafeSettings *a,const sPoKeysFailsafeSettings *b) {
    return a->bFailSafeEnabled==b->bFailSafeEnabled && a->bFailSafePeripherals==b->bFailSafePeripherals &&
        !memcmp(a->bFailSafeIO,b->bFailSafeIO,7) && !memcmp(a->bFailSafePWM,b->bFailSafePWM,6) &&
        !memcmp(a->bFailSafePoExtBus,b->bFailSafePoExtBus,10);
}
static int set_failsafe(context *c,const sPoKeysFailsafeSettings *wanted) {
    c->dev->failsafeSettings=*wanted;
    if(PK_FailsafeSettingsSet(c->dev)!=PK_OK || PK_FailsafeSettingsGet(c->dev)!=PK_OK ||
       !same_failsafe(&c->dev->failsafeSettings,wanted))
        return trip(c,PKC_TRANSFER,"Failsafe settings acknowledgement/readback failed; safe state retained where possible");
    return 0;
}
int32_t pkc_prepare(void *ctx,const pkc_expectation *e,uint32_t size) {
    context *c=(context *)ctx; pkc_config cfg,wanted,after;
    sPoKeysFailsafeSettings protection;
    int32_t positions[8]; uint32_t i,p; int r;
    if(!e || size!=sizeof(*e) || e->abi!=PKC_ABI) return PKC_ARGUMENT;
    if(connected(c)) return PKC_NOT_CONNECTED;
    c->verified=0;
    if(c->faulted || c->armed || c->gating_changed_mask || c->first_jog_used || c->spindle_test_used)
        return fail(c,PKC_STATE,"Prepare requires a fresh disarmed connection without unresolved faults or gating");
    if((r=read_config(c,&cfg))!=0 || (r=validate_expected(c,e,&cfg,1))!=0) return r;
    memcpy(positions,c->dev->PEv2.CurrentPosition,sizeof(positions));
    wanted=cfg;
    protection=c->dev->failsafeSettings;
    protection.bFailSafePeripherals|=8;
    if(e->pwm_channel>=0) {
        protection.bFailSafePeripherals|=4;
        protection.bFailSafePWM[e->pwm_channel]=0;
        wanted.pwm_duty[e->pwm_channel]=0; wanted.pwm_enabled[e->pwm_channel]=1;
        wanted.pwm_period=cfg.pwm_clock_hz/e->pwm_frequency_hz;
        if(e->enable_pe_output>=0) {
            uint32_t mask=1u<<e->enable_pe_output;
            wanted.pe_oc_outputs=(wanted.pe_oc_outputs&~mask)|(!e->enable_active_high?mask:0);
        }
        p=e->enable_pin;
        if(p) {
            uint8_t mask=(uint8_t)(1u<<((p-1)%8));
            protection.bFailSafePeripherals|=1;
            protection.bFailSafeIO[(p-1)/8]=(uint8_t)((protection.bFailSafeIO[(p-1)/8]&~mask)|(!e->enable_active_high?mask:0));
        }
        p=e->direction_pin;
        if(p) {
            uint8_t mask=(uint8_t)(1u<<((p-1)%8));
            protection.bFailSafePeripherals|=1;
            protection.bFailSafeIO[(p-1)/8]=(uint8_t)((protection.bFailSafeIO[(p-1)/8]&~mask)|(e->cw_level?mask:0));
        }
    }
    /* From this point, the connection owns only the reviewed OFF/STOP action.
       Never restore energized outputs or remove protection after a failure. */
    c->expected=*e; c->output_mapping_validated=e->pwm_channel>=0; c->owns_outputs=1;
    if(spindle_off(c)!=0) return trip(c,PKC_TRANSFER,"Prepare could not confirm spindle OFF");
    /* Clearing a previous watchdog emergency is an explicit reset, not arm. */
    c->dev->PEv2.PulseEngineStateSetup=PK_PEState_peSTOPPED;
    c->dev->PEv2.LimitOverrideSetup=0; c->dev->PEv2.AxisEnabledMask=0;
    if(PK_PEv2_PulseEngineStateSet(c->dev)!=PK_OK || PK_PEv2_StatusGet(c->dev)!=PK_OK ||
       c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED || faults(c) ||
       memcmp(positions,c->dev->PEv2.CurrentPosition,sizeof(positions)))
        return trip(c,PKC_STATE,"Prepare reset did not confirm STOPPED with unchanged counters");
    if(cfg.emergency_pin==1 && reset_input_clear(c,&cfg)!=1)
        return trip(c,PKC_STATE,"Default E-stop input is active or unreadable after the outputs-off reset");
    if(PK_PEv2_BufferClear(c->dev)!=PK_OK)
        return trip(c,PKC_TRANSFER,"Prepare could not clear stale motion buffer");
    for(i=0;i<cfg.axes;i++) if(e->controlled_axes_mask&(1u<<i)) {
        uint8_t buffered=(uint8_t)(cfg.axis_config[i]&~(PK_AC_INTERNAL_PLANNER|PK_AC_POSITION_MODE));
        wanted.axis_config[i]=buffered;
        if(buffered!=cfg.axis_config[i]) {
            c->dev->PEv2.param1=(uint8_t)i;
            /* Refresh all fields sent by the official single-axis setter.
               Keep direction, limits, tuning, pins and position counters. */
            if(PK_PEv2_AxisConfigurationGet(c->dev)!=PK_OK ||
               c->dev->PEv2.AxesConfig[i]!=cfg.axis_config[i])
                return trip(c,PKC_CONFIG,"XYZ motor mode changed during startup preparation");
            c->dev->PEv2.AxesConfig[i]=buffered;
            if(PK_PEv2_AxisConfigurationSet(c->dev)!=PK_OK ||
               PK_PEv2_AxisConfigurationGet(c->dev)!=PK_OK ||
               c->dev->PEv2.AxesConfig[i]!=buffered)
                return trip(c,PKC_TRANSFER,"XYZ buffered-motion setup could not be confirmed; motion remains disabled");
        }
    }
    if(e->pwm_channel>=0) {
        c->dev->PWM.PWMperiod=wanted.pwm_period;
        c->dev->PWM.PWMenabledChannels[e->pwm_channel]=1;
        if(PK_PWMConfigurationSet(c->dev)!=PK_OK || PK_PWMConfigurationGet(c->dev)!=PK_OK)
            return trip(c,PKC_TRANSFER,"Prepare PWM configuration acknowledgement/readback failed");
        for(i=0;i<6;i++) if(c->dev->PWM.PWMduty[i]!=wanted.pwm_duty[i] ||
                            c->dev->PWM.PWMenabledChannels[i]!=wanted.pwm_enabled[i])
            return trip(c,PKC_CONFIG,"PWM readback differs from the reviewed preparation");
        if(c->dev->PWM.PWMperiod!=wanted.pwm_period)
            return trip(c,PKC_CONFIG,"PWM period readback differs from preparation");
    }
    /* Stage safe targets only while the watchdog was already disabled.
       An existing enabled watchdog is never disabled for staging. */
    if(!cfg.failsafe_ticks && (r=set_failsafe(c,&protection))!=0) return r;
    protection.bFailSafeEnabled=3;
    if((r=set_failsafe(c,&protection))!=0) return r;
    wanted.failsafe_ticks=3; wanted.failsafe_peripherals=protection.bFailSafePeripherals;
    for(i=0;i<7;i++) wanted.failsafe_io[i]=protection.bFailSafeIO[i];
    for(i=0;i<6;i++) wanted.failsafe_pwm[i]=protection.bFailSafePWM[i];
    wanted.fingerprint=hash_config(&wanted);
    if((r=read_config(c,&after))!=0) return r;
    if(after.fingerprint!=wanted.fingerprint || memcmp(&after,&wanted,sizeof(after)) ||
       c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED || faults(c) ||
       memcmp(positions,c->dev->PEv2.CurrentPosition,sizeof(positions)))
        return trip(c,PKC_CONFIG,"Prepare final state/configuration differs from the reviewed changes");
    c->verified=0; c->armed=0; c->error[0]=0;
    return 0;
}
/* Reset after a controller stop, on this same connection. Before 1.11.2 a stop that tripped this
   connection (the controller's watchdog state 101, "PoKeys reported a fault") could only be
   cleared by Disconnect and Connect: Prepare and verify refuse a tripped connection, and the motor
   settings changed for arming stay changed while the controller is not STOPPED. This performs what
   that reconnect plus Prepare did, under Prepare's guards: nothing armed, moving or under test; the
   same controller and configuration; no active fault input; watchdog protection on and no power in
   stop states; a verified inactive E-stop input (or none assigned); counters unchanged. A limit
   stop (100) is never cleared here. Afterwards the controller is STOPPED with outputs OFF and its
   own motor settings restored; motion stays disabled until the normal Prepare, verify and arm.
   Returns 0 with nothing written when there is nothing to clear. */
/* Once a reset has begun, any failure leaves the link or the controller in doubt. Record the real
   cause so a later Reset refuses and the service drops the connection: Disconnect and Connect, as
   for every fault other than a stop the controller itself reported. */
static int reset_fault_lost(context *c,int r) {
    if(r<0) { c->faulted=1; c->fault_code=r==PKC_FAULT?PKC_STATE:r; c->verified=0; }
    return r;
}
int32_t pkc_reset_fault(void *ctx,const pkc_expectation *e,uint32_t size) {
    context *c=(context *)ctx; pkc_config cfg,original; int32_t positions[8]; uint32_t i,reference,state;
    int r,clear;
    if(!e || size!=sizeof(*e) || e->abi!=PKC_ABI) return PKC_ARGUMENT;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(c->armed || c->streaming || c->draining || c->held || c->hold_pending ||
       c->first_jog_active || c->probe_active || c->spindle_test_active)
        return fail(c,PKC_STATE,"Reset after a stop needs stopped, disabled outputs");
    if(c->first_jog_used || c->spindle_test_used)
        return fail(c,PKC_STATE,"After a first-jog or spindle test, disconnect and connect before Reset");
    /* Only a stop the controller itself reported. A lost reply or an uncertain settings write
       leaves the link or the settings in doubt: those still need Disconnect and Connect. */
    if(c->faulted && c->fault_code!=PKC_FAULT)
        return fail(c,PKC_STATE,"This fault needs Disconnect and Connect before Reset");
    if((r=read_status(c))!=0) return reset_fault_lost(c,r);
    if(!c->faulted && !c->gating_changed_mask && !c->motion_ack_uncertain &&
       c->dev->PEv2.PulseEngineState==PK_PEState_peSTOPPED && !c->dev->PEv2.AxisEnabledMask)
        return 0;
    if((r=read_config(c,&cfg))!=0) return reset_fault_lost(c,r);
    /* Refusals from here to the first write change nothing; the operator may fix the cause
       (release E-stop, clear an input) and press Reset again. */
    if(e->serial!=c->dev->DeviceData.SerialNumber || cfg.fingerprint!=e->fingerprint || cfg.axes!=e->axes)
        return fail(c,PKC_CONFIG,"Configuration changed or belongs to a different controller");
    if(e->fault_inputs_reviewed!=1)
        return fail(c,PKC_CONFIG,"External fault input mapping and polarity must be explicitly reviewed");
    /* The controller must hold exactly the configuration this connection enabled motion with,
       apart from the output gating this connection applied itself. Anything else (another program,
       a settings change after the stop) is reviewed after Disconnect and Connect, never rewritten. */
    if(!c->reference_known)
        return fail(c,PKC_STATE,"This connection has no verified settings to compare; Disconnect and Connect");
    original=cfg;
    for(i=0;i<c->gating_axes && i<8;i++) if(c->gating_changed_mask&(1u<<i)) {
        /* Our gated byte, or the original byte if its restore was applied but not acknowledged. */
        if(cfg.axis_config[i]!=(uint32_t)c->gated_axis_config[i] &&
           cfg.axis_config[i]!=(uint32_t)c->original_axis_config[i])
            return fail(c,PKC_CONFIG,"Controller motor settings changed after the stop. Nothing was changed; Disconnect and Connect to review them");
        original.axis_config[i]=c->original_axis_config[i];
    }
    /* Live output states are not settings: the watchdog or the stop may have switched relays, OC
       outputs or PWM duty off. Reset switches the spindle OFF itself, and Prepare verifies the
       outputs afterwards. */
    original.pe_relay_outputs=c->reference_config.pe_relay_outputs;
    original.pe_oc_outputs=c->reference_config.pe_oc_outputs;
    memcpy(original.pwm_duty,c->reference_config.pwm_duty,sizeof(original.pwm_duty));
    reference=c->reference_config.fingerprint;
    if(hash_config(&original)!=reference)
        return fail(c,PKC_CONFIG,"Controller settings changed after the stop. Nothing was changed; Disconnect and Connect to review them");
    if(fault_inputs(c,e))
        return fail(c,PKC_STATE,"A fault, limit or soft-limit input is active. Clear it, then press Reset. Nothing was changed");
    state=c->dev->PEv2.PulseEngineState;
    if(c->dev->PEv2.AxisEnabledMask || (state!=PK_PEState_peSTOPPED && state!=PK_PEState_peSTOP_EMERGENCY))
        return fail(c,PKC_STATE,state==PK_PEState_peSTOP_LIMIT ?
            "Controller is stopped on a limit switch. Clear the limit, then press Reset. Nothing was changed" :
            "Controller is not in a stop Reset can clear. Nothing was changed; Disconnect and Connect");
    if(state==PK_PEState_peSTOP_EMERGENCY) {
        if(!cfg.failsafe_ticks || !(cfg.failsafe_peripherals&8) || (cfg.enable_state_mask&0x77))
            return fail(c,PKC_STATE,"Controller is in its emergency stop state (101) and cannot be reset from here: its watchdog is off or it powers outputs while stopped. Nothing was changed");
        clear=reset_input_clear(c,&cfg);
        if(clear<0) return reset_fault_lost(c,clear);
        if(clear!=1)
            return fail(c,PKC_STATE,"Controller is in its emergency stop state (101) and the E-stop input is active. Release E-stop, then press Reset. Nothing was changed");
    }
    memcpy(positions,c->dev->PEv2.CurrentPosition,sizeof(positions));
    /* Writes from here on. Outputs OFF before leaving the stop state, as Prepare does. */
    if(c->owns_outputs && c->output_mapping_validated && spindle_off(c)!=0)
        return reset_fault_lost(c,trip(c,PKC_TRANSFER,"Reset could not confirm spindle OFF"));
    if((r=settings_stop_reset(c,&cfg))!=0) return reset_fault_lost(c,r);
    if(restore_axis_gating(c)!=0)
        return reset_fault_lost(c,trip(c,PKC_STATE,"Reset could not restore the controller's motor settings after the stop; disconnect and connect"));
    if(PK_PEv2_BufferClear(c->dev)!=PK_OK)
        return reset_fault_lost(c,trip(c,PKC_TRANSFER,"Reset could not clear the stale motion buffer"));
    if((r=read_status(c))!=0) return reset_fault_lost(c,r);
    if(c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED || c->dev->PEv2.AxisEnabledMask ||
       faults_for(c,e) || memcmp(positions,c->dev->PEv2.CurrentPosition,sizeof(positions)))
        return reset_fault_lost(c,trip(c,PKC_STATE,"Reset did not confirm STOPPED with unchanged counters"));
    c->faulted=0; c->fault_code=0; c->motion_ack_uncertain=0;
    c->verified=0; c->armed=0; c->reference_invalidated=1; c->error[0]=0;
    return 0;
}
static int arm_outputs(context *c,const pkc_config *view) {
    pkc_config cfg=*view; int r; uint32_t i;
    c->owns_outputs=1;
    c->runtime_generator=cfg.generator; c->runtime_capacity=c->dev->PEv2.info.bufferDepth;
    c->held=0; c->hold_pending=0; c->hold_poll=0;
    c->reference_invalidated=0; c->stop_confirmed=0; c->trailing_zero_slots=0;
    c->accepted_slots=0; c->submitted_batches=0; c->last_requested_slots=0; c->last_accepted_slots=0;
    c->last_transfer_us=0; c->max_transfer_us=0;
    c->gating_axes=cfg.axes;
    c->reference_config=cfg; c->reference_known=1;
    for(i=0;i<cfg.axes;i++) c->original_axis_config[i]=(uint8_t)cfg.axis_config[i];
    /* Global slot count remains unchanged. Per-axis output masking is opt-in
       in PoKeys firmware, so a selected-axis state command alone is insufficient. */
    for(i=0;i<cfg.axes;i++) {
        uint8_t gated=(uint8_t)(cfg.axis_config[i]|PK_AC_ENABLED_MASKED);
        if(!(c->expected.controlled_axes_mask&(1u<<i)))
            gated&=(uint8_t)~(PK_AC_ENABLED|PK_AC_INTERNAL_PLANNER|PK_AC_POSITION_MODE|PK_AC_FAST_OUTPUT);
        c->gated_axis_config[i]=gated;
        if(gated!=c->original_axis_config[i]) {
            c->gating_changed_mask|=1u<<i; /* ACK loss may still mean applied. */
            c->dev->PEv2.param1=(uint8_t)i;
            c->dev->PEv2.AxesConfig[i]=gated;
            if(PK_PEv2_AxisConfigurationSet(c->dev)!=PK_OK ||
               PK_PEv2_AxisConfigurationGet(c->dev)!=PK_OK ||
               c->dev->PEv2.AxesConfig[i]!=gated)
                return trip(c,PKC_TRANSFER,"Unable to apply and verify XYZ-only output gating");
        }
    }
    if(PK_PEv2_StatusGet(c->dev)!=PK_OK || c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED)
        return trip(c,PKC_STATE,"Controller left STOPPED while applying XYZ-only output gating");
    /* Axis-to-PWM/fast-output synchronization must not reinterpret ordinary
       XYZ pulse counts as output commands left over from another application.
       These are explicit volatile arming changes, never saved to EEPROM. */
    c->dev->PEv2.SyncFastOutputsAxisID=0;
    memset(c->dev->PEv2.SyncFastOutputsMapping,0,8);
    if(PK_PEv2_SyncedPWMSetup(c->dev,0,0,0)!=PK_OK || PK_PEv2_SyncOutputsSetup(c->dev)!=PK_OK)
        return trip(c,PKC_TRANSFER,"Unable to disable synchronized output mappings before arming");
    if(spindle_off(c)!=0 || PK_PEv2_BufferClear(c->dev)!=PK_OK)
        return trip(c,PKC_TRANSFER,"Unable to establish an empty motion buffer and spindle-off state");
    c->dev->PEv2.PulseEngineStateSetup=PK_PEState_peRUNNING;
    c->dev->PEv2.LimitOverrideSetup=0;
    c->dev->PEv2.AxisEnabledMask=(uint8_t)c->expected.controlled_axes_mask;
    if(PK_PEv2_PulseEngineStateSet(c->dev)!=PK_OK)
        return trip(c,PKC_TRANSFER,"Arm acknowledgement failed");
    c->armed=1;
    if((r=read_status(c))!=0) return r;
    c->buffer_end=0; c->streaming=0;
    for(i=0;i<8;i++) c->target[i]=c->dev->PEv2.CurrentPosition[i];
    c->motion_ack_uncertain=0; c->fault_code=0;
    return 0;
}
int32_t pkc_arm(void *ctx) {
    context *c=(context *)ctx; pkc_config cfg; int r;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(!c->verified || c->faulted || c->armed || c->first_jog_used || c->spindle_test_used)
        return fail(c,PKC_STATE,"Explicit verified, disarmed configuration required");
    if((r=read_config(c,&cfg))!=0) return r;
    if(cfg.fingerprint!=c->expected.fingerprint || c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED || faults(c))
        return trip(c,PKC_CONFIG,"Configuration/state changed since verification");
    return arm_outputs(c,&cfg);
}
static int32_t pkc_first_jog_start_strict(void *ctx,const pkc_expectation *e,uint32_t size,
    const int32_t *counts,uint32_t frames,uint32_t axes,uint32_t axis,uint32_t saved_setup_reviewed,
    uint32_t pulse_limit,uint32_t frame_limit,uint32_t min_pulse_spacing) {
    context *c=(context *)ctx; pkc_config cfg; uint32_t i,j,pulses=0,last_pulse=0;
    int direction=0,r; int64_t position;
    if(!e || size!=sizeof(*e) || e->abi!=PKC_ABI || !counts || !frames ||
       !pulse_limit || pulse_limit>PKC_FIRST_JOG_MAX_PULSES ||
       !frame_limit || frame_limit>PKC_FIRST_JOG_MAX_FRAMES || frames>frame_limit ||
       (min_pulse_spacing!=1 && min_pulse_spacing!=10) ||
       axes<3 || axes>8 || axes!=e->axes || axis>2)
        return fail(c,PKC_ARGUMENT,"Invalid first-jog budget: 1..3200 pulses, 1..60000 ms, pulse spacing 1 or 10 ms required");
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(c->armed || c->faulted || c->first_jog_used || c->gating_changed_mask || c->spindle_test_used)
        return fail(c,PKC_STATE,"First jog requires a fresh disarmed connection; only one attempt per connection");
    if(!(e->controlled_axes_mask&(1u<<axis)))
        return fail(c,PKC_CONFIG,"Selected first-jog motor is disabled in the reviewed configuration");
    c->verified=0;
    if(saved_setup_reviewed!=1 || e->physical_estop_verified!=1 || e->pwm_channel<0)
        return fail(c,PKC_CONFIG,"First jog requires reviewed saved setup, independent E-stop and mapped spindle OFF");
    /* Precheck the entire finite plan before taking control of any output.
       Direction/scale/spindle verification flags are not changed or invented. */
    for(i=0;i<frames;i++) for(j=0;j<axes;j++) {
        int32_t v=counts[i*axes+j];
        if((j!=axis && v) || v < -1 || v > 1)
            return fail(c,PKC_ARGUMENT,"First jog permits one pulse per slot on one selected XYZ axis only");
        if(v) {
            if(++pulses>pulse_limit || (direction && v!=direction) ||
               (pulses>1 && i-last_pulse<min_pulse_spacing))
                return fail(c,PKC_ARGUMENT,"First jog exceeds declared pulse budget or violates one direction / declared pulse spacing");
            direction=v; last_pulse=i;
        }
    }
    if(pulses!=pulse_limit)
        return fail(c,PKC_ARGUMENT,"First-jog plan pulse count must equal the explicitly declared pulse budget");
    if((r=read_config(c,&cfg))!=0 || (r=validate_expected(c,e,&cfg,2))!=0) return r;
    if(cfg.failsafe_ticks!=3 || (cfg.enable_state_mask&0x77))
        return fail(c,PKC_CONFIG,"First jog requires a 300 ms watchdog and no motor/charge-pump power in stop/error states");
    position=c->dev->PEv2.CurrentPosition[axis];
    for(i=0;i<frames;i++) {
        position+=counts[i*axes+axis];
        if(position<INT32_MIN || position>INT32_MAX ||
           ((cfg.axis_config[axis]&PK_AC_SOFT_LIMIT_ENABLED) &&
            (position<cfg.soft_min[axis] || position>cfg.soft_max[axis])))
            return fail(c,PKC_POSITION,"First jog exceeds controller counter range or enabled controller soft limits");
    }
    c->first_jog_frames=(int32_t *)malloc((size_t)frames*axes*sizeof(int32_t));
    if(!c->first_jog_frames) return fail(c,PKC_ARGUMENT,"Unable to retain bounded first-jog plan");
    memcpy(c->first_jog_frames,counts,(size_t)frames*axes*sizeof(int32_t));
    c->expected=*e; c->output_mapping_validated=1;
    c->first_jog_count=frames; c->first_jog_cursor=0; c->first_jog_used=1; c->first_jog_active=1;
    c->first_jog_deadline=microseconds()+((ULONGLONG)frames+500u)*1000u;
    return arm_outputs(c,&cfg);
}
int32_t pkc_submit(void *ctx,const int32_t *counts,uint32_t frames,uint32_t axes,uint32_t *accepted) {
    return pkc_submit_interruptible(ctx,counts,frames,axes,accepted,NULL,NULL);
}
int32_t pkc_submit_interruptible(void *ctx,const int32_t *counts,uint32_t frames,uint32_t axes,
    uint32_t *accepted,pkc_cancel_probe probe,void *user) {
    context *c=(context *)ctx; uint32_t i,j,limit,n,used_timeout=0; uint16_t word; ULONGLONG before; int r,zero;
    int64_t preflight[8];
    if(accepted) *accepted=0;
    if(!counts || !accepted || !frames || !axes || axes>8) return PKC_ARGUMENT;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(c->held || c->hold_pending)
        return trip(c,PKC_STATE,"Explicit resume is required before submitting motion from a hold");
    if(!c->armed || c->faulted || c->motion_ack_uncertain || c->draining || axes!=c->expected.axes)
        return fail(c,PKC_STATE,"Verified and armed controller required for motion");
    if(c->first_jog_active && !c->first_jog_submit)
        return trip(c,PKC_STATE,"Generic motion submission is prohibited during a bounded first jog");
    if(c->probe_active && !c->probe_submit)
        return trip(c,PKC_STATE,"Generic motion submission is prohibited during a bounded probe");
    if(probe && probe(user))
        return fail(c,PKC_CANCELLED,"Motion submission cancelled before send; Stop required");
    if((r=runtime_configuration(c))!=0) return r;
    limit=(c->dev->connectionType==PK_DeviceType_NetworkDevice?448:56)/(2*axes);
    if(frames>limit) return fail(c,PKC_ARGUMENT,"Motion batch exceeds device packet capacity");
    before=microseconds();
    if(c->streaming && before>=c->buffer_end && (c->probe_active || c->first_jog_active))
        return trip(c,PKC_UNDERRUN,"Motion buffer may have run dry; automatic continuation is prohibited");
    memcpy(preflight,c->target,sizeof(preflight));
    memset(c->dev->PEv2.MotionBuffer,0,448);
    for(i=0;i<frames;i++) for(j=0;j<axes;j++) {
        int64_t value=counts[i*axes+j];
        if(!(c->expected.controlled_axes_mask&(1u<<j)) && value!=0)
            return trip(c,PKC_ARGUMENT,"Nonzero motion on an uncontrolled axis is prohibited");
        if(value>c->expected.max_pulses_per_slot || value<-(int64_t)c->expected.max_pulses_per_slot)
            return trip(c,PKC_ARGUMENT,"Motion frame exceeds commissioned pulse-rate limit");
        preflight[j]+=value;
        if(preflight[j]>INT32_MAX || preflight[j]<INT32_MIN)
            return trip(c,PKC_POSITION,"Controller position range would be exceeded");
        word=(uint16_t)(value<0 ? ((-value)|0x8000) : value);
        c->dev->PEv2.MotionBuffer[(i*axes+j)*2]=(uint8_t)word;
        c->dev->PEv2.MotionBuffer[(i*axes+j)*2+1]=(uint8_t)(word>>8);
    }
    c->dev->PEv2.newMotionBufferEntries=(uint8_t)frames;
    c->submitted_batches++; c->last_requested_slots=frames; c->last_accepted_slots=0;
#ifdef PKC_TRANSPORT_DIAGNOSTICS
    if(c->dev->connectionType==PK_DeviceType_NetworkDevice) {
        /* Wait for this SAME response (never a resend). Probing and the first jog keep the
           strict rule: only while acknowledged motion remains, with one packet plus a reply in
           reserve. Everything else waits LINK_WAIT_MS like Mach3; the machine pauses if its
           queue runs empty and continues when the reply arrives. Stop can interrupt the wait. */
        ULONGLONG deadline=0;
        if(c->probe_active || c->first_jog_active) {
            const ULONGLONG reserve=((ULONGLONG)limit+STRICT_REPLY_MS)*1000u;
            if(c->streaming && c->buffer_end>before+reserve+(ULONGLONG)STRICT_REPLY_MS*1000u)
                deadline=c->buffer_end-reserve;
        } else
            deadline=before+LINK_WAIT_US;
        PK_SetEthernetMotionWait(c->dev,deadline,probe,user);
    }
#endif
    {
        /* Probing and the first jog keep the strict reply limit for their motion packets. */
        const uint32_t saved=c->dev->socketTimeout;
        if(c->probe_active || c->first_jog_active) c->dev->socketTimeout=STRICT_REPLY_MS;
        used_timeout=(c->probe_active || c->first_jog_active) ? STRICT_REPLY_MS :
            (c->dev->connectionType==PK_DeviceType_NetworkDevice ? LINK_WAIT_MS : saved);
        r=c->dev->connectionType==PK_DeviceType_NetworkDevice ? PK_PEv2_BufferFillLarge_16(c->dev) : PK_PEv2_BufferFill_16(c->dev);
        c->dev->socketTimeout=saved;
    }
    c->last_transfer_us=microseconds()-before;
    if(c->last_transfer_us>c->max_transfer_us) c->max_transfer_us=c->last_transfer_us;
    if(r!=PK_OK) {
        char detail[768]="", message[1024];
#ifdef PKC_TRANSPORT_DIAGNOSTICS
        if(c->dev->connectionType==PK_DeviceType_NetworkDevice &&
           (PK_GetEthernetWaitOutcome(c->dev)&2u)) {
            const uint32_t outcome=PK_GetEthernetWaitOutcome(c->dev);
            if(outcome&1u) {
                c->motion_ack_uncertain=1; c->reference_invalidated=1;
                c->verified=0; c->fault_code=PKC_CANCELLED;
            }
            PK_GetEthernetDiagnostic(c->dev,detail,sizeof(detail));
            snprintf(message,sizeof(message),"%s%s%s",(outcome&1u)?
                "Motion ACK wait cancelled; Stop required and prior acceptance remains uncertain":
                "Motion submission cancelled before send; Stop required",
                detail[0]?"; ":"",detail);
            return fail(c,PKC_CANCELLED,message);
        }
        /* Save the failed motion request before trip() sends STOP/OFF and
           overwrites the thread-local transport record. Memory only. */
        if(c->dev->connectionType==PK_DeviceType_NetworkDevice)
            PK_GetEthernetDiagnostic(c->dev,detail,sizeof(detail));
#endif
        snprintf(message,sizeof(message),
            "Motion acknowledgement missing; no frames may be replayed (sdk=%d; timeout_ms=%u; requested=%u; horizon_us=%llu%s%s)",
            r,used_timeout,frames,
            (unsigned long long)(c->buffer_end>before?c->buffer_end-before:0),
            detail[0]?"; ":"",detail);
        c->motion_ack_uncertain=1;
        return trip(c,PKC_TRANSFER,message);
    }
    n=c->dev->PEv2.motionBufferEntriesAccepted;
    if(n>frames) {
        c->motion_ack_uncertain=1;
        return trip(c,PKC_TRANSFER,"Invalid accepted-frame count from PoKeys");
    }
    c->last_accepted_slots=n; c->accepted_slots+=n;
    for(i=0;i<n;i++) {
        zero=1;
        for(j=0;j<axes;j++) {
            if(counts[i*axes+j]) zero=0;
            c->target[j]+=counts[i*axes+j];
            if(c->target[j]>INT32_MAX || c->target[j]<INT32_MIN)
                return trip(c,PKC_POSITION,"Controller position range exceeded");
        }
        if(zero) { if(c->trailing_zero_slots<UINT32_MAX) c->trailing_zero_slots++; }
        else c->trailing_zero_slots=0;
    }
    if((r=runtime_configuration(c))!=0) return r;
    if(faults(c) || (c->dev->PEv2.PulseEngineState!=PK_PEState_peRUNNING &&
       !(c->probe_active && (c->dev->PEv2.PulseEngineState==PK_PEState_peHYBRIDPROBE_STOPPING ||
                            c->dev->PEv2.PulseEngineState==PK_PEState_peHYBRIDPROBE_COMPLETE))))
        return trip(c,PKC_FAULT,"PoKeys fault during motion transfer");
    if(c->streaming && microseconds()>=c->buffer_end && (c->probe_active || c->first_jog_active))
        return trip(c,PKC_UNDERRUN,"Motion buffer may have run dry during acknowledgement; automatic continuation is prohibited");
    if(n) {
        /* After a pause the new frames started no earlier than this packet was sent, so counting
           from the later of the old queue end and the send time never overstates what is queued. */
        const ULONGLONG base=c->streaming ? (c->buffer_end>before ? c->buffer_end : before) : before;
        c->buffer_end=base+(ULONGLONG)n*1000;
        c->streaming=1;
    }
    *accepted=n;
    return 0;
}
static int32_t pkc_first_jog_step_strict(void *ctx) {
    context *c=(context *)ctx; uint32_t frames,limit,accepted=0,i; int r;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(!c->first_jog_active || !c->armed || c->faulted)
        return fail(c,PKC_STATE,"No active first-jog test; reconnect before another attempt");
    if(microseconds()>=c->first_jog_deadline)
        return trip(c,PKC_UNDERRUN,"First-jog deadline expired; disconnect before another test");
    if(c->first_jog_cursor<c->first_jog_count) {
        limit=(c->dev->connectionType==PK_DeviceType_NetworkDevice?448:56)/(2*c->expected.axes);
        frames=c->first_jog_count-c->first_jog_cursor;
        if(frames>limit) frames=limit;
        c->first_jog_submit=1;
        r=pkc_submit(c,c->first_jog_frames+(size_t)c->first_jog_cursor*c->expected.axes,
                     frames,c->expected.axes,&accepted);
        c->first_jog_submit=0;
        if(r) return r;
        c->first_jog_cursor+=accepted;
        if(c->first_jog_cursor<c->first_jog_count) return 1;
    }
    /* Enter final drain in the same call as the final ACK: a short planned
       segment may have drained already, which is not a midstream underrun. */
    c->first_jog_submit=1;
    r=pkc_finish_motion_step(c);
    c->first_jog_submit=0;
    if(r) return r;
    if(stop_outputs(c)!=0) return trip(c,PKC_TRANSFER,"First-jog final STOP/OFF could not be confirmed");
    c->verified=0;
    if(PK_PEv2_StatusGet(c->dev)!=PK_OK || c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED)
        return trip(c,PKC_TRANSFER,"First-jog controller did not confirm STOPPED");
    for(i=0;i<c->expected.axes;i++) if(c->target[i]!=c->dev->PEv2.CurrentPosition[i])
        return trip(c,PKC_POSITION,"First-jog counters changed during final STOP");
    return 0;
}
int32_t pkc_finish_motion_step(void *ctx) {
    context *c=(context *)ctx; uint32_t i; int r;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(!c->armed || c->faulted) return fail(c,PKC_STATE,"Controller is not armed");
    if(c->held || (c->hold_pending && !c->hold_poll))
        return trip(c,PKC_STATE,"Use the explicit hold API while a hold is pending or established");
    if(c->first_jog_active && !c->first_jog_submit)
        return trip(c,PKC_STATE,"Generic drain is prohibited during a bounded first jog");
    if(c->probe_active)
        return trip(c,PKC_STATE,"Use the bounded probe completion API while probing");
    /* The public protocol has no exact queue-occupancy read. Use a conservative
       150 ms drain window, then verify every final count. Never resume midway. */
    if(!c->draining) {
        c->draining=1;
        c->drain_deadline=microseconds()+150000;
    }
    {
        /* Verify the final counts only from a status read that was SENT after the drain
           deadline. A slow reply to an earlier read reports where the axes were when it was
           asked, possibly while the last queued slots were still playing. */
        const ULONGLONG asked=microseconds();
        if((r=read_status(c))!=0) return r;
        if(asked<c->drain_deadline) return 1;
    }
    for(i=0;i<c->expected.axes;i++)
        if(c->target[i]!=c->dev->PEv2.CurrentPosition[i])
            return trip(c,PKC_POSITION,"Final hardware counts differ from acknowledged planned counts");
    c->streaming=0; c->draining=0; c->buffer_end=0;
    return 0;
}
int32_t pkc_hold_start(void *ctx,const int32_t *positions,uint32_t axes) {
    context *c=(context *)ctx; uint32_t i;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(!c->armed || !c->verified || c->faulted || c->first_jog_active || c->probe_active || c->held || c->hold_pending || c->draining)
        return fail(c,PKC_STATE,"Hold requires an active normally commissioned motion session");
    if(!positions || axes!=c->expected.axes)
        return trip(c,PKC_ARGUMENT,"Hold checkpoint must include every configured controller slot");
    if(c->trailing_zero_slots<20)
        return trip(c,PKC_STATE,"Hold requires at least 20 acknowledged zero-tail slots after planned deceleration");
    for(i=0;i<axes;i++) if(c->target[i]!=positions[i])
        return trip(c,PKC_POSITION,"Hold checkpoint differs from acknowledged motion target");
    /* The caller has reached a planned final segment. Mark its drain before
       reading status so that normal final-tail exhaustion is not an underrun. */
    c->hold_pending=1; c->draining=1; c->drain_deadline=microseconds()+150000;
    return read_status(c);
}
int32_t pkc_hold_step(void *ctx) {
    context *c=(context *)ctx; int r;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(!c->hold_pending || !c->armed || !c->verified || c->faulted)
        return fail(c,PKC_STATE,"No resumable hold is pending");
    c->hold_poll=1; r=pkc_finish_motion_step(c); c->hold_poll=0;
    if(r) return r;
    c->hold_pending=0; c->held=1;
    return 0;
}
int32_t pkc_resume_from_hold(void *ctx) {
    context *c=(context *)ctx; int r;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(!c->held || c->hold_pending || !c->armed || !c->verified || c->faulted || c->first_jog_active)
        return fail(c,PKC_STATE,"Only an established healthy hold may resume; Stop and faults require a new session");
    if((r=read_status(c))!=0) return r;
    /* No state write, buffer clear, position reset or implicit replay. The
       next accepted segment establishes a fresh conservative motion horizon. */
    c->held=0; c->trailing_zero_slots=0; c->streaming=0; c->buffer_end=0;
    return 0;
}
/* Read-only requests made while the controller is known idle (nothing queued, not probing)
   may wait 100 ms instead of 20 ms and are asked once more on failure. Repeating a read
   cannot move the machine, and the transport drops the abandoned reply. This is never
   used for motion, writes, STOP, or while a search is running. */
static int stationary_tolerant(const context *c) {
    return c->dev->connectionType==PK_DeviceType_NetworkDevice && idle_status_allowed(c);
}
static int probe_configuration_read(context *c) {
    uint32_t previous=c->dev->socketTimeout; int attempt, r=PK_OK, tolerant=stationary_tolerant(c) && !c->strict_call;
    const ULONGLONG until=microseconds()+(ULONGLONG)LINK_WAIT_MS*1000u;
    c->dev->socketTimeout=tolerant?LINK_WAIT_MS:STRICT_REPLY_MS;
    for(attempt=0;attempt<(tolerant?STATUS_TRIES:1);attempt++) {
        if(attempt) {
            const ULONGLONG now=microseconds();
            if(now+(ULONGLONG)STRICT_REPLY_MS*1000u>=until) break;
            c->read_retries++;
            c->dev->socketTimeout=(uint32_t)((until-now)/1000u);
            if(c->dev->socketTimeout==100u) c->dev->socketTimeout=99u;
        }
        c->dev->PEv2.param1=2;
        r=PK_PinConfigurationGet(c->dev);
        if(r==PK_OK) r=PK_PEv2_AxisConfigurationGet(c->dev);
        if(r==PK_OK) break;
    }
    c->dev->socketTimeout=previous;
    return r;
}
static int probe_level_read(context *c,uint8_t pin,uint8_t *raw) {
    uint32_t previous=c->dev->socketTimeout; int attempt, r=PK_OK, tolerant=stationary_tolerant(c) && !c->strict_call;
    const ULONGLONG until=microseconds()+(ULONGLONG)LINK_WAIT_MS*1000u;
    c->dev->socketTimeout=tolerant?LINK_WAIT_MS:STRICT_REPLY_MS;
    for(attempt=0;attempt<(tolerant?STATUS_TRIES:1);attempt++) {
        if(attempt) {
            const ULONGLONG now=microseconds();
            if(now+(ULONGLONG)STRICT_REPLY_MS*1000u>=until) break;
            c->read_retries++;
            c->dev->socketTimeout=(uint32_t)((until-now)/1000u);
            if(c->dev->socketTimeout==100u) c->dev->socketTimeout=99u;
        }
        r=PK_DigitalIOGetSingle(c->dev,pin,raw);
        if(r==PK_OK) break;
    }
    c->dev->socketTimeout=previous;
    return r;
}
static int32_t probe_input_read(context *c,const pkc_probe_mapping *m,uint32_t mapping_size,
                                pkc_probe_input *out,uint32_t size,int fresh) {
    uint8_t raw; ULONGLONG now;
    if(!m || mapping_size!=sizeof(*m) || m->abi!=PKC_ABI || !out || size!=sizeof(*out) ||
       m->pin_number<1 || m->pin_number>55 || m->active_low>1 || m->input_verified>1)
        return fail(c,PKC_ARGUMENT,"Select an explicit physical PoKeys probe pin and polarity");
    if(connected(c)) return PKC_NOT_CONNECTED;
    memset(out,0,sizeof(*out)); out->abi=PKC_ABI; out->pin_number=m->pin_number;
    if(m->pin_number>c->dev->info.iPinCount)
        return fail(c,PKC_CONFIG,"Probe pin is unavailable on this controller");
    /* This entry point contains reads only, including on error. In particular,
       testing a proposed input never configures it or changes any output.
       The contact check polls every 25 ms; the pin and axis configuration is re-read
       at most twice a second, and always immediately before a search starts. */
    now=microseconds();
    if(fresh || !c->probe_cfg_at || c->probe_cfg_pin!=m->pin_number || now-c->probe_cfg_at>500000u) {
        c->probe_cfg_at=0;
        if(probe_configuration_read(c)!=PK_OK)
            return fail(c,PKC_TRANSFER,"Probe input configuration read failed");
        c->probe_cfg_pin=m->pin_number;
        c->probe_cfg_function=c->dev->Pins[m->pin_number-1].PinFunction;
        c->probe_cfg_filter=c->dev->PEv2.FilterProbeInput;
        c->probe_cfg_at=now?now:1;
    }
    out->pin_function=c->probe_cfg_function;
    out->probe_filter=c->probe_cfg_filter;
    if((out->pin_function&~PK_PinCap_invertPin)!=PK_PinCap_digitalInput)
        return fail(c,PKC_CONFIG,"Probe requires an existing digital input");
    if(probe_level_read(c,(uint8_t)(m->pin_number-1),&raw)!=PK_OK || raw>1)
        return fail(c,PKC_TRANSFER,"Probe input read failed or returned an invalid level");
    /* GPIO reads include the configured pin inversion. Expose the physical
       level so the operator's LOW-contact selection keeps the same meaning
       after Mach3 configures pin 19 as 2 | 128 (inverted digital input). */
    out->raw_input=raw^((out->pin_function&PK_PinCap_invertPin)!=0);
    out->active=out->raw_input^m->active_low;
    return 0;
}
int32_t pkc_get_probe_input(void *ctx,const pkc_probe_mapping *m,uint32_t mapping_size,
                           pkc_probe_input *out,uint32_t size) {
    return probe_input_read((context *)ctx,m,mapping_size,out,size,0);
}
int32_t pkc_probe_start(void *ctx,const pkc_probe_mapping *m,uint32_t size,
                        const int32_t *counts,uint32_t frames,uint32_t axes,uint32_t max_pulses) {
    return pkc_probe_start_signed(ctx,m,size,counts,frames,axes,max_pulses,-1);
}
static int32_t pkc_probe_start_signed_strict(void *ctx,const pkc_probe_mapping *m,uint32_t size,
                        const int32_t *counts,uint32_t frames,uint32_t axes,uint32_t max_pulses,
                        int32_t raw_z_direction) {
    context *c=(context *)ctx; pkc_probe_input input; uint32_t i,j,pulses=0; int r;
    int64_t endpoint; uint8_t run=0;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(!m || size!=sizeof(*m) || m->abi!=PKC_ABI || m->input_verified!=1 ||
       !counts || frames<1 || frames>60000 || max_pulses<1 || max_pulses>3200 || axes!=c->expected.axes ||
       (raw_z_direction!=-1 && raw_z_direction!=1))
        return fail(c,PKC_ARGUMENT,"Probe requires a verified mapping and finite exact pulse budget (1..3200, <=60000 slots)");
    if(!c->armed || !c->verified || c->faulted || c->first_jog_active || c->probe_active ||
       c->streaming || c->draining || c->held || c->hold_pending)
        return fail(c,PKC_STATE,"Probe requires a normally commissioned armed-idle controller");
    if(!(c->expected.controlled_axes_mask&4u))
        return fail(c,PKC_CONFIG,"Z motor is disabled; probing is unavailable");
    if(c->expected.pwm_channel<0 || !c->output_mapping_validated || c->spindle_rpm!=0)
        return fail(c,PKC_STATE,"Commissioned spindle mapping must already be OFF before probing");
    for(i=0;i<frames;i++) for(j=0;j<axes;j++) {
        int32_t value=counts[(size_t)i*axes+j];
        if((j!=2 && value) || (j==2 && value!=0 && value!=raw_z_direction))
            return fail(c,PKC_ARGUMENT,"Probe requires the declared Z direction with at most one pulse per slot");
        if(value) pulses++;
    }
    if(pulses!=max_pulses)
        return fail(c,PKC_ARGUMENT,"Probe plan does not match its exact declared pulse budget");
    if((r=read_status(c))!=0) return r;
    if((r=probe_input_read(c,m,size,&input,sizeof(input),1))!=0) return r;
    if(input.active) return fail(c,PKC_STATE,"Probe input must be inactive before approach");
    endpoint=(int64_t)c->dev->PEv2.CurrentPosition[2]+(int64_t)raw_z_direction*pulses;
    if(endpoint<INT32_MIN || endpoint>INT32_MAX || ((c->dev->PEv2.AxesConfig[2]&PK_AC_SOFT_LIMIT_ENABLED) &&
       (endpoint<c->dev->PEv2.SoftLimitMinimum[2] || endpoint>c->dev->PEv2.SoftLimitMaximum[2] ||
        c->dev->PEv2.CurrentPosition[2]<c->dev->PEv2.SoftLimitMinimum[2] ||
        c->dev->PEv2.CurrentPosition[2]>c->dev->PEv2.SoftLimitMaximum[2])))
        return fail(c,PKC_POSITION,"Probe approach exceeds counter range or enabled controller soft limits");
    for(i=0;i<8;i++) if(c->target[i]!=c->dev->PEv2.CurrentPosition[i])
        return trip(c,PKC_POSITION,"Controller counters changed before the probe approach");
    if(PK_PWMConfigurationGet(c->dev)!=PK_OK)
        return trip(c,PKC_TRANSFER,"Probe spindle PWM readback failed");
    if(c->expected.enable_pe_output>=0) {
        if(PK_PEv2_ExternalOutputsGet(c->dev)!=PK_OK)
            return trip(c,PKC_TRANSFER,"Probe spindle run output readback failed");
        run=(uint8_t)((c->dev->PEv2.ExternalOCOutputs>>c->expected.enable_pe_output)&1);
    } else if(PK_DigitalIOGetSingle(c->dev,(uint8_t)(c->expected.enable_pin-1),&run)!=PK_OK)
        return trip(c,PKC_TRANSFER,"Probe spindle run output readback failed");
    if(c->dev->PWM.PWMduty[c->expected.pwm_channel]!=0 || run==c->expected.enable_active_high)
        return trip(c,PKC_STATE,"Spindle OFF readback is required before probing");
    c->probe_frames=(int32_t *)malloc((size_t)frames*axes*sizeof(int32_t));
    if(!c->probe_frames) return fail(c,PKC_ARGUMENT,"Unable to retain bounded probe plan");
    memcpy(c->probe_frames,counts,(size_t)frames*axes*sizeof(int32_t));
    memcpy(c->probe_initial,c->dev->PEv2.CurrentPosition,sizeof(c->probe_initial));
    memset(&c->probe_result,0,sizeof(c->probe_result)); c->probe_result.abi=PKC_ABI;
    c->probe_mapping=*m; c->probe_count=frames; c->probe_cursor=0;
    c->probe_end_z=(int32_t)endpoint; c->probe_direction=raw_z_direction;
    c->probe_active=1; c->probe_stopping=0;
    c->probe_deadline=microseconds()+((ULONGLONG)frames+1000)*1000;
    if(spindle_off(c)!=0) return trip(c,PKC_TRANSFER,"Probe spindle OFF acknowledgement/readback failed");
    /* GPIO physical pin N maps to protocol N+8. Capture selects the contact
       level in the controller's configured input domain, not our physical
       active-low checkbox. The working Mach3 setup uses pin function 130,
       ProbingPin=27 and ProbingPinInvert=1, copied unchanged to packet byte45.
       LOW contact therefore selects 1 on an inverted input, 0 otherwise.
       See docs/verification/probe-mach3-20261031 for the bounded evidence. */
    c->dev->PEv2.ProbeInput=(uint8_t)(m->pin_number+8);
    c->dev->PEv2.ProbeInputPolarity=(uint8_t)(!m->active_low^
        ((input.pin_function&PK_PinCap_invertPin)!=0));
    c->probe_capture_started=1; /* A missing ACK can still mean capture armed. */
    if(PK_PEv2_ProbingHybridStart(c->dev)!=PK_OK)
        return trip(c,PKC_TRANSFER,"Hybrid probe start acknowledgement failed; approach will not be replayed");
    return read_status(c);
}
static int probe_complete(context *c,int triggered) {
    uint32_t i; int32_t stopped[8];
    c->probe_result.accepted_frames=c->probe_cursor;
    memcpy(c->probe_result.stopped_positions,c->dev->PEv2.CurrentPosition,
           sizeof(c->probe_result.stopped_positions));
    /* COMPLETE is stationary. Remove the unused approach before Finish can
       restore normal operation; never expose a stale suffix to RUNNING. */
    if(PK_PEv2_BufferClear(c->dev)!=PK_OK)
        return trip(c,PKC_TRANSFER,"Unused probe approach frames could not be cleared");
    if(triggered) {
        if(PK_PEv2_ProbingFinish(c->dev)!=PK_OK)
            return trip(c,PKC_TRANSFER,"Latched probe result could not be read");
        c->probe_result.probe_status=c->dev->PEv2.ProbeStatus;
        memcpy(c->probe_result.latched_positions,c->dev->PEv2.ProbePosition,
               sizeof(c->probe_result.latched_positions));
        /* Protocol completion status is a per-axis bitmap; require Z. State41
           is independently required by the caller, so a stale latch is never
           accepted merely because the ordinary input is currently active. */
        if(!(c->probe_result.probe_status&4))
            return trip(c,PKC_STATE,"Hardware probe completion did not confirm the Z latch");
        if(c->probe_result.latched_positions[2]==c->probe_initial[2]) {
            char message[512];
            snprintf(message,sizeof(message),"Probe reported contact without Z approach "
                "(pin=%u; polarity=%u; initial_z=%ld; latched_z=%ld; current_z=%ld; frames=%u); "
                "no retract or work-zero update was allowed",
                c->probe_mapping.pin_number,c->probe_mapping.active_low,
                (long)c->probe_initial[2],(long)c->probe_result.latched_positions[2],
                (long)c->dev->PEv2.CurrentPosition[2],c->probe_cursor);
            return trip(c,PKC_STATE,message);
        }
        /* The hardware latch records the contact instant. A later GPIO read
           can be OPEN after release/bounce and cannot invalidate that latch.
           The host records the later input separately, requires release before
           the next search, and checks agreement between both contact positions. */
    } else if(PK_PEv2_ProbingFinishSimple(c->dev)!=PK_OK)
        return trip(c,PKC_TRANSFER,"No-contact probe capture could not be cleared");
    c->probe_capture_started=0;
    if(PK_PEv2_StatusGet(c->dev)!=PK_OK || faults(c))
        return trip(c,PKC_TRANSFER,"Stopped probe position could not be read without a fault");
    if(c->dev->PEv2.PulseEngineState!=PK_PEState_peRUNNING &&
       c->dev->PEv2.PulseEngineState!=PK_PEState_peHYBRIDPROBE_COMPLETE &&
       c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED)
        return trip(c,PKC_STATE,"Unexpected controller state after probe completion");
    memcpy(stopped,c->dev->PEv2.CurrentPosition,sizeof(stopped));
    for(i=0;i<8;i++) {
        int32_t latch=c->probe_result.latched_positions[i];
        if((i!=2 && (stopped[i]!=c->probe_initial[i] || (triggered && latch!=c->probe_initial[i]))) ||
           (i==2 && ((int64_t)c->probe_direction*((int64_t)stopped[i]-c->probe_initial[i])<0 ||
             (int64_t)c->probe_direction*((int64_t)stopped[i]-c->probe_end_z)>0 ||
             (triggered && ((int64_t)c->probe_direction*((int64_t)latch-c->probe_initial[i])<0 ||
                            (int64_t)c->probe_direction*((int64_t)latch-stopped[i])>0)))))
            return trip(c,PKC_POSITION,"Latched/stopped probe counts are outside the declared approach");
        c->target[i]=stopped[i];
    }
    c->probe_result.accepted_frames=c->probe_cursor;
    if(stop_outputs(c)!=0 || PK_PEv2_StatusGet(c->dev)!=PK_OK ||
       c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED || faults(c))
        return trip(c,PKC_TRANSFER,"Probe final STOP/OFF could not be confirmed");
    if(memcmp(stopped,c->dev->PEv2.CurrentPosition,sizeof(stopped)))
        return trip(c,PKC_POSITION,"Probe counters changed during final STOP");
    c->probe_result.triggered=(uint32_t)triggered;
    c->probe_result.stop_confirmed=1; c->probe_result.positions_verified=1;
    memcpy(c->probe_result.stopped_positions,stopped,sizeof(stopped));
    c->verified=0; /* A later retract is a separate, explicitly verified arm. */
    return 0;
}
static int32_t pkc_probe_step_strict(void *ctx,pkc_probe_result *out,uint32_t size) {
    context *c=(context *)ctx; uint32_t limit,frames,n=0,i,state; int r;
    if(!out || size!=sizeof(*out)) return PKC_ARGUMENT;
    memset(out,0,sizeof(*out)); out->abi=PKC_ABI;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(!c->probe_active || !c->armed || !c->verified || c->faulted)
        return fail(c,PKC_STATE,"No active normally commissioned probe approach");
    if((r=read_status(c))!=0) return r;
    state=c->dev->PEv2.PulseEngineState;
    if(!c->probe_cursor && (state==PK_PEState_peHYBRIDPROBE_STOPPING ||
                            state==PK_PEState_peHYBRIDPROBE_COMPLETE))
        return trip(c,PKC_STATE,"Hardware probe triggered before approach frames were sent; check probe polarity/input. No retract was commanded");
    if(state==PK_PEState_peHYBRIDPROBE_COMPLETE) {
        r=probe_complete(c,1);
        /* Preserve partial capture evidence on failure. Success flags remain
           false until bounded positions and final STOP have been verified. */
        *out=c->probe_result;
        return r;
    }
    if(state==PK_PEState_peHYBRIDPROBE_STOPPING) {
        if(!c->probe_stopping) { c->probe_stopping=1; c->probe_stop_deadline=microseconds()+500000; }
        if(microseconds()>=c->probe_stop_deadline)
            return trip(c,PKC_STATE,"Hardware probe stop did not complete within 500 ms");
        return 1;
    }
    if(c->probe_stopping)
        return trip(c,PKC_STATE,"Hardware probe left stopping without a completed contact latch");
    if(c->probe_cursor<c->probe_count) {
        limit=(c->dev->connectionType==PK_DeviceType_NetworkDevice?448:56)/(2*c->expected.axes);
        frames=c->probe_count-c->probe_cursor; if(frames>limit) frames=limit;
        c->probe_submit=1;
        r=pkc_submit(c,c->probe_frames+(size_t)c->probe_cursor*c->expected.axes,
                     frames,c->expected.axes,&n);
        c->probe_submit=0;
        if(r) return r;
        c->probe_cursor+=n;
        if(c->probe_cursor<c->probe_count) return 1;
        c->draining=1; c->drain_deadline=microseconds()+150000;
    }
    if(microseconds()<c->drain_deadline) return 1;
    for(i=0;i<8;i++) if(c->target[i]!=c->dev->PEv2.CurrentPosition[i])
        return trip(c,PKC_POSITION,"No-contact probe endpoint differs from acknowledged counts");
    r=probe_complete(c,0); if(!r) *out=c->probe_result; return r;
}
int32_t pkc_finish_motion(void *ctx) {
    int r;
    /* Compatibility entry point. Python uses the step API to allow a Stop
       call between polls instead of holding its lock throughout the drain. */
    while((r=pkc_finish_motion_step(ctx))==1) Sleep(5);
    return r;
}
int32_t pkc_disarm(void *ctx) {
    context *c=(context *)ctx;
    if(connected(c)) return PKC_NOT_CONNECTED;
    /* Cancellation revokes an unarmed approval too. A read-only connection
       owns no outputs and therefore must send no STOP/output commands. */
    c->verified=0; c->reference_invalidated=1;
    if(!c->owns_outputs) return 0;
    if(stop_outputs(c)!=0) return trip(c,PKC_TRANSFER,"Stop could not be confirmed; use the physical E-stop");
    {
        const uint32_t saved=c->dev->socketTimeout; int r;
        if(saved>STOP_REPLY_MS) c->dev->socketTimeout=STOP_REPLY_MS;
        r=PK_PEv2_StatusGet(c->dev);
        c->dev->socketTimeout=saved;
        if(r!=PK_OK || c->dev->PEv2.PulseEngineState!=PK_PEState_peSTOPPED)
            return trip(c,PKC_TRANSFER,"Controller did not confirm STOPPED");
    }
    return 0;
}
int32_t pkc_spindle(void *ctx,double rpm,int32_t direction) {
    context *c=(context *)ctx; uint32_t duty; int r;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(!isfinite(rpm) || rpm<0 || direction < -1 || direction>1) return PKC_ARGUMENT;
    if(c->first_jog_active)
        return trip(c,PKC_STATE,"Spindle commands are prohibited during a bounded first jog");
    if(c->probe_active)
        return trip(c,PKC_STATE,"Spindle commands are prohibited during a bounded probe");
    if(!c->expected.spindle_verified || c->expected.pwm_channel<0)
        return fail(c,PKC_CONFIG,"Spindle mapping has not been commissioned");
    if(rpm==0) return spindle_off(c)==0?0:trip(c,PKC_TRANSFER,"Spindle off could not be confirmed");
    /* A fully drained verified hold may start its spindle before motion is
       explicitly resumed. A pending deceleration may not change outputs. */
    if(c->hold_pending)
        return fail(c,PKC_STATE,"Wait for a verified hold before requesting spindle ON");
    if(!c->armed || c->faulted || !direction || rpm>c->expected.spindle_max_rpm ||
       (direction<0 && !c->expected.direction_pin)) return fail(c,PKC_STATE,"Invalid or unarmed spindle request");
    if(c->streaming || c->draining) return fail(c,PKC_STATE,"Drain motion at a barrier before changing the spindle");
    if(c->spindle_rpm>0 && direction!=c->spindle_direction)
        return fail(c,PKC_STATE,"Stop the spindle before reversing direction");
    if((r=read_status(c))!=0) return r;
    if(c->expected.direction_pin && PK_DigitalIOSetSingle(c->dev,(uint8_t)(c->expected.direction_pin-1),
        (uint8_t)(direction>0?c->expected.cw_level:!c->expected.cw_level))!=PK_OK)
        return trip(c,PKC_TRANSFER,"Spindle direction acknowledgement failed");
    duty=(uint32_t)(rpm/c->expected.spindle_max_rpm*c->dev->PWM.PWMperiod+0.5);
    c->dev->PWM.PWMduty[c->expected.pwm_channel]=duty;
    if(PK_PWMUpdate(c->dev)!=PK_OK || run_output(c,1)!=0)
        return trip(c,PKC_TRANSFER,"Spindle start acknowledgement/readback failed");
    c->spindle_rpm=rpm; c->spindle_direction=direction;
    return 0;
}
static int32_t pkc_spindle_test_start_strict(void *ctx,const pkc_expectation *e,uint32_t size,
    uint32_t duration_ms,uint32_t operator_ready) {
    context *c=(context *)ctx; pkc_config cfg; int r; uint32_t duty;
    if(!e || size!=sizeof(*e) || e->abi!=PKC_ABI || !duration_ms || duration_ms>5000)
        return fail(c,PKC_ARGUMENT,"Spindle test duration must be 1..5000 ms");
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(c->faulted || c->armed || c->first_jog_used || c->spindle_test_used ||
       c->gating_changed_mask || !c->owns_outputs || !c->output_mapping_validated)
        return fail(c,PKC_STATE,"Spindle test requires a fresh outputs-OFF preparation");
    if(operator_ready!=1 || e->physical_estop_verified!=1 || e->pwm_channel!=5 ||
       e->pwm_pin_number!=17 || e->enable_pe_output!=2 || e->enable_pin || e->direction_pin ||
       e->enable_active_high!=1 || e->spindle_max_rpm!=18000 ||
       e->spindle_verified || e->pe_output_failsafe_verified)
        return fail(c,PKC_CONFIG,"Review spindle test clearance, E-stop and Relay 1 / PWM pin 17 mapping");
    if((r=read_config(c,&cfg))!=0 || (r=validate_expected(c,e,&cfg,2))!=0) return r;
    if(c->dev->PEv2.AxisEnabledMask || (cfg.enable_state_mask&0x77) || reset_input_clear(c,&cfg)!=1)
        return fail(c,PKC_STATE,"Spindle test requires disabled axes and an inactive verified E-stop input");
    c->expected=*e; c->verified=0; c->spindle_test_used=1; c->spindle_test_active=1;
    memcpy(c->spindle_test_positions,c->dev->PEv2.CurrentPosition,sizeof(c->spindle_test_positions));
    c->spindle_test_deadline=microseconds()+(ULONGLONG)duration_ms*1000;
    duty=cfg.pwm_period/2;
    c->dev->PWM.PWMduty[5]=duty;
    if(PK_PWMUpdate(c->dev)!=PK_OK || PK_PWMConfigurationGet(c->dev)!=PK_OK ||
       c->dev->PWM.PWMduty[5]!=duty || run_output(c,1)!=0)
        return trip(c,PKC_TRANSFER,"Spindle test start acknowledgement/readback failed");
    c->spindle_rpm=9000; c->spindle_direction=1;
    return read_status(c);
}
static int32_t pkc_spindle_test_step_strict(void *ctx) {
    context *c=(context *)ctx; int r;
    if(connected(c)) return PKC_NOT_CONNECTED;
    if(!c->spindle_test_used || c->faulted)
        return fail(c,PKC_STATE,"No valid spindle test is active");
    if((r=read_status(c))!=0) return r;
    return c->spindle_test_active?1:0;
}
int32_t pkc_disconnect(void *ctx) {
    context *c=(context *)ctx; int r=0;
    if(!c) return PKC_ARGUMENT;
    if(c->dev) {
        if(c->owns_outputs && stop_outputs(c)!=0) r=fail(c,PKC_TRANSFER,"Disconnect stop unconfirmed; use physical E-stop");
        PK_DisconnectDevice(c->dev); c->dev=NULL;
    }
    c->verified=0; c->armed=0; c->owns_outputs=0; c->streaming=0;
    return r;
}
void pkc_destroy(void *ctx) { if(ctx) { pkc_disconnect(ctx); free(ctx); } }

/* Probing, the first test jog and the spindle test keep the strict reply limit on EVERY
   transfer they make: quick, certain news matters more there than riding through. */
static uint32_t strict_begin(void *ctx) {
    context *c=(context *)ctx; uint32_t saved;
    if(!c || !c->dev) return 0;
    saved=c->dev->socketTimeout; c->dev->socketTimeout=STRICT_REPLY_MS;
    c->strict_call=1;
    return saved;
}
static void strict_end(void *ctx,uint32_t saved) {
    context *c=(context *)ctx;
    if(c) c->strict_call=0;
    if(c && c->dev && saved) c->dev->socketTimeout=saved;
}
int32_t pkc_first_jog_start(void *ctx,const pkc_expectation *e,uint32_t size,
    const int32_t *counts,uint32_t frames,uint32_t axes,uint32_t axis,uint32_t saved_setup_reviewed,
    uint32_t pulse_limit,uint32_t frame_limit,uint32_t min_pulse_spacing) {
    const uint32_t saved=strict_begin(ctx);
    const int32_t r=pkc_first_jog_start_strict(ctx,e,size,counts,frames,axes,axis,saved_setup_reviewed,pulse_limit,frame_limit,min_pulse_spacing);
    strict_end(ctx,saved);
    return r;
}
int32_t pkc_first_jog_step(void *ctx) {
    const uint32_t saved=strict_begin(ctx);
    const int32_t r=pkc_first_jog_step_strict(ctx);
    strict_end(ctx,saved);
    return r;
}
int32_t pkc_probe_start_signed(void *ctx,const pkc_probe_mapping *m,uint32_t size,
                        const int32_t *counts,uint32_t frames,uint32_t axes,uint32_t max_pulses,
                        int32_t raw_z_direction) {
    const uint32_t saved=strict_begin(ctx);
    const int32_t r=pkc_probe_start_signed_strict(ctx,m,size,counts,frames,axes,max_pulses,raw_z_direction);
    strict_end(ctx,saved);
    return r;
}
int32_t pkc_probe_step(void *ctx,pkc_probe_result *out,uint32_t size) {
    const uint32_t saved=strict_begin(ctx);
    const int32_t r=pkc_probe_step_strict(ctx,out,size);
    strict_end(ctx,saved);
    return r;
}
int32_t pkc_spindle_test_start(void *ctx,const pkc_expectation *e,uint32_t size,
    uint32_t duration_ms,uint32_t operator_ready) {
    const uint32_t saved=strict_begin(ctx);
    const int32_t r=pkc_spindle_test_start_strict(ctx,e,size,duration_ms,operator_ready);
    strict_end(ctx,saved);
    return r;
}
int32_t pkc_spindle_test_step(void *ctx) {
    const uint32_t saved=strict_begin(ctx);
    const int32_t r=pkc_spindle_test_step_strict(ctx);
    strict_end(ctx,saved);
    return r;
}
