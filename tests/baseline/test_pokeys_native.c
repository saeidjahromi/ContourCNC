/* Link-only PoKeys substitute used by the native ABI tests. No hardware API,
   sockets, HID calls or real device handles occur anywhere in this file. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <windows.h>
#define POKEYSDLL
#define POKEYSDLLEXPORT
#include "PoKeysLib.h"

static sPoKeysDevice *active;
static int backlash_reads, backlash_fail;
static int submits, writes, accepted_override=-1, fail_submit, bad_position;
static uint64_t motion_ready_deadline;
static int32_t (*motion_cancel_probe)(void *);
static void *motion_cancel_user;
static uint32_t motion_wait_outcome;
static int original_configs[8], hardware_configs[8], max_enable_mask, axis_writes;
static int fail_arm_state, refuse_stop, fail_axis_set, unsafe_restore;
static uint16_t last_words[224];
static uint8_t hardware_relay, hardware_oc, hardware_pwm_enabled[6];
static uint32_t hardware_pwm_duty[6], hardware_pwm_period;
static sPoKeysFailsafeSettings hardware_failsafe;
static int events[4096], event_count, failure_event, change_counter_on_stop;
static int submit_delay, delay_at=-1, delay_once_ms;
static int fail_after_accept, fail_status, status_reads, fail_status_once;
static uint32_t status_timeouts[4096], submit_timeout;
static uint32_t minimum_read_timeout;
static int command_timeout_violations, retry_violations;
static const char *transport_diagnostic="";
static int queue_capacity, queue_count, queue_head, enqueued_total, consumed_total;
static int32_t queued[128][8];
static uint64_t queue_time, last_contact, max_silence_us;
static int probe_capture, probe_trigger_after, probe_overshoot, probe_delay_ms, probe_never_complete;
static int probe_pin, probe_active_low, probe_start_z, probe_status_mask=4, probe_input_failure;
static int probe_polarity, probe_open_on_finish;
static int probe_latch_axis=-1, probe_latch_delta, probe_discarded, probe_leftovers_at_finish;
static int32_t probe_latched[8];
static uint64_t probe_ready_at;
static int settings_readback_mismatch;
static int digital_scan_cached;
static uint8_t physical_before_scan[55];
static uint8_t last_setup[6];
static void restore_scan(sPoKeysDevice *d) {
    uint32_t i;
    if(digital_scan_cached) {
        for(i=0;i<55;i++) d->Pins[i].DigitalValueGet=physical_before_scan[i];
        digital_scan_cached=0;
    }
}

static uint64_t mock_us(void) {
    LARGE_INTEGER n,f; QueryPerformanceCounter(&n); QueryPerformanceFrequency(&f);
    return ((uint64_t)n.QuadPart/(uint64_t)f.QuadPart)*1000000u+
           (((uint64_t)n.QuadPart%(uint64_t)f.QuadPart)*1000000u)/(uint64_t)f.QuadPart;
}
static void advance_device(sPoKeysDevice *d) {
    uint64_t now=mock_us(), slots;
    int i;
    if(!queue_capacity) return;
    if(hardware_failsafe.bFailSafeEnabled && last_contact &&
       now-last_contact>=(uint64_t)hardware_failsafe.bFailSafeEnabled*100000u) {
        if(hardware_failsafe.bFailSafePeripherals&8) {
            d->PEv2.PulseEngineState=PK_PEState_peSTOP_EMERGENCY;
            queue_count=0; queue_head=0;
        }
        if(hardware_failsafe.bFailSafePeripherals&4)
            for(i=0;i<6;i++) hardware_pwm_duty[i]=hardware_pwm_period*hardware_failsafe.bFailSafePWM[i]/100;
        /* Dedicated relay clearing is deliberately not assumed by the mock. */
    }
    if(d->PEv2.PulseEngineState==PK_PEState_peHYBRIDPROBE_STOPPING &&
       !probe_never_complete && now>=probe_ready_at)
        d->PEv2.PulseEngineState=PK_PEState_peHYBRIDPROBE_COMPLETE;
    /* Model configured digital input level and capture target separately.
       Mach3's working pin-function 130 / capture-level 1 combination is
       the regression fixture; physical contact pulls the pin LOW. */
    if(probe_capture && d->PEv2.PulseEngineState==PK_PEState_peRUNNING &&
       (d->Pins[probe_pin-1].DigitalValueGet^
        ((d->Pins[probe_pin-1].PinFunction&PK_PinCap_invertPin)!=0))==probe_polarity) {
        memcpy(probe_latched,d->PEv2.CurrentPosition,sizeof(probe_latched));
        d->PEv2.PulseEngineState=PK_PEState_peHYBRIDPROBE_STOPPING;
        probe_ready_at=now+(uint64_t)probe_delay_ms*1000;
    }
    if(d->PEv2.PulseEngineState!=PK_PEState_peRUNNING || !queue_count) { queue_time=now; return; }
    slots=(now-queue_time)/1000;
    while(slots && queue_count) {
        if(!bad_position) for(i=0;i<8;i++) d->PEv2.CurrentPosition[i]+=queued[queue_head][i];
        queue_head=(queue_head+1)%128; queue_count--; consumed_total++;
        queue_time+=1000; slots--;
        if(probe_capture && probe_trigger_after>0 &&
           llabs((int64_t)d->PEv2.CurrentPosition[2]-probe_start_z)>=probe_trigger_after) {
            d->Pins[probe_pin-1].DigitalValueGet=(uint8_t)!probe_active_low;
            if((d->Pins[probe_pin-1].DigitalValueGet^
                ((d->Pins[probe_pin-1].PinFunction&PK_PinCap_invertPin)!=0))!=probe_polarity) continue;
            memcpy(probe_latched,d->PEv2.CurrentPosition,sizeof(probe_latched));
            d->PEv2.CurrentPosition[2]+=(d->PEv2.CurrentPosition[2]>=probe_start_z?1:-1)*probe_overshoot;
            d->PEv2.PulseEngineState=PK_PEState_peHYBRIDPROBE_STOPPING;
            probe_ready_at=now+(uint64_t)probe_delay_ms*1000;
            break;
        }
    }
    if(!queue_count) queue_time=now;
}
static void contact(sPoKeysDevice *d) {
    uint64_t now=mock_us();
    /* Longest time the controller heard nothing while its watchdog was armed. */
    if(hardware_failsafe.bFailSafeEnabled && last_contact && now-last_contact>max_silence_us)
        max_silence_us=now-last_contact;
    advance_device(d); last_contact=now;
}

static void command_budget(sPoKeysDevice *d) {
    transport_diagnostic="tcp stage=mock_command";
    if(d->socketTimeout!=20) command_timeout_violations++;
    if(d->sendRetries || d->readRetries) retry_violations++;
}

static int record(int kind) {
    if(active) { command_budget(active); contact(active); }
    writes++;
    if(event_count<4096) events[event_count++]=kind;
    if(failure_event==kind) { failure_event=0; return -10; }
    return 0;
}

static uint32_t mock_serial=12345;
__declspec(dllexport) void pkm_serial(uint32_t serial) { mock_serial=serial; }
__declspec(dllexport) void pkm_reset(void) {
    backlash_reads=backlash_fail=0;
    mock_serial=12345;
    submits=writes=fail_submit=bad_position=0; accepted_override=-1;
    motion_ready_deadline=0;
    motion_cancel_probe=NULL; motion_cancel_user=NULL; motion_wait_outcome=0;
    max_enable_mask=axis_writes=fail_arm_state=refuse_stop=fail_axis_set=unsafe_restore=0;
    memset(last_setup,0,sizeof(last_setup));
    event_count=failure_event=change_counter_on_stop=0;
    submit_delay=0; delay_at=-1; delay_once_ms=0;
    fail_after_accept=fail_status=status_reads=fail_status_once=0;
    memset(status_timeouts,0,sizeof(status_timeouts)); submit_timeout=0;
    minimum_read_timeout=0;
    command_timeout_violations=retry_violations=0;
    transport_diagnostic="";
    queue_capacity=queue_count=queue_head=enqueued_total=consumed_total=0;
    queue_time=last_contact=0; max_silence_us=0;
    probe_capture=probe_trigger_after=probe_overshoot=probe_never_complete=probe_input_failure=0;
    probe_pin=19; probe_active_low=1; probe_delay_ms=10; probe_status_mask=4;
    probe_polarity=probe_open_on_finish=0;
    probe_latch_axis=-1; probe_latch_delta=probe_discarded=probe_leftovers_at_finish=0;
    memset(probe_latched,0,sizeof(probe_latched)); probe_ready_at=0;
    settings_readback_mismatch=0;
    digital_scan_cached=0;
}
__declspec(dllexport) void pkm_settings_fixture(void) {
    int i;
    active->info.iBasicEncoderCount=25; active->info.iEncodersCount=25;
    active->info.iMatrixKeyboard=1; active->info.iPoNET=1;
    active->PEv2.EmergencyInputPin=0; /* Operator fixture: independent, unwired E-stop. */
    if(!active->Encoders) active->Encoders=calloc(25,sizeof(sPoKeysEncoder));
    active->matrixKB.matrixKBheight=1; active->matrixKB.matrixKBwidth=1;
    for(i=0;i<8;i++) active->PEv2.HomingSpeed[i]=50;
}
__declspec(dllexport) void pkm_settings_mismatch(int value) { settings_readback_mismatch=value; }
/* What Mach3's PoKeys plugin leaves behind: home switches enabled, Y/Z enable polarity inverted. */
__declspec(dllexport) void pkm_foreign_host_settings(void) {
    active->PEv2.AxesSwitchConfig[0]=4; active->PEv2.AxesSwitchConfig[1]=68; active->PEv2.AxesSwitchConfig[2]=68;
    active->PEv2.InvertAxisEnable[1]=1; active->PEv2.InvertAxisEnable[2]=1;
    active->PEv2.MaxSpeed[2]=20.f;
}
__declspec(dllexport) int pkm_submits(void) { return submits; }
__declspec(dllexport) const char *pkm_diagnostic(void) { return transport_diagnostic; }
__declspec(dllexport) void PK_SetEthernetMotionReadyDeadline(sPoKeysDevice *d,uint64_t deadline) {
    (void)d; motion_ready_deadline=deadline; /* Loopback verifies the reader. */
    motion_cancel_probe=NULL; motion_cancel_user=NULL; motion_wait_outcome=0;
}
__declspec(dllexport) void PK_SetEthernetMotionWait(sPoKeysDevice *d,uint64_t deadline,
    int32_t (*probe)(void *),void *user) {
    PK_SetEthernetMotionReadyDeadline(d,deadline);
    motion_cancel_probe=probe; motion_cancel_user=user;
}
__declspec(dllexport) uint32_t PK_GetEthernetWaitOutcome(sPoKeysDevice *d) {
    (void)d; return motion_wait_outcome;
}
__declspec(dllexport) uint64_t pkm_motion_ready_deadline(void) { return motion_ready_deadline; }
__declspec(dllexport) int32_t PK_GetEthernetDiagnostic(sPoKeysDevice *d,char *output,uint32_t capacity) {
    (void)d;
    if(!output || !capacity) return 0;
    snprintf(output,capacity,"%s",transport_diagnostic);
    return transport_diagnostic[0]!=0;
}
__declspec(dllexport) int32_t PK_GetEthernetConnectionDiagnostic(char *output,uint32_t capacity) {
    if(output && capacity) output[0]=0;
    return 0;
}
__declspec(dllexport) int pkm_writes(void) { return writes; }
__declspec(dllexport) void pkm_accept(int n) { accepted_override=n; }
__declspec(dllexport) void pkm_fail_submit(int n) { fail_submit=n; }
__declspec(dllexport) void pkm_bad_position(int n) { bad_position=n; }
__declspec(dllexport) uint16_t pkm_word(int n) { return last_words[n]; }
__declspec(dllexport) void pkm_state(int n) { active->PEv2.PulseEngineState=(uint8_t)n; }
__declspec(dllexport) int pkm_engine_state(void) { return active->PEv2.PulseEngineState; }
__declspec(dllexport) void pkm_position(int n) { active->PEv2.CurrentPosition[0]=n; }
__declspec(dllexport) int pkm_max_silence_us(void) { return (int)max_silence_us; }
__declspec(dllexport) void pkm_reset_silence(void) { max_silence_us=0; }
__declspec(dllexport) void pkm_failsafe(int n) { hardware_failsafe.bFailSafeEnabled=(uint8_t)n; }
__declspec(dllexport) void pkm_axisconfig(int n) { hardware_configs[0]=n; active->PEv2.AxesConfig[0]=(uint8_t)n; }
__declspec(dllexport) void pkm_axisconfig_at(int axis,int n) { hardware_configs[axis]=n; active->PEv2.AxesConfig[axis]=(uint8_t)n; }
__declspec(dllexport) void pkm_slot(int n) { active->PEv2.info.slotTiming=(uint8_t)n; }
__declspec(dllexport) void pkm_axes(int n) {
    int i; active->PEv2.PulseEngineEnabled=(uint8_t)n;
    if(n==8) active->PEv2.PulseGeneratorType=128;
    for(i=0;i<n;i++) {
        original_configs[i]=hardware_configs[i]=(i==1 || i==2)?3:1;
        active->PEv2.AxesConfig[i]=(uint8_t)hardware_configs[i];
    }
}
__declspec(dllexport) int pkm_hardware_config(int i) { return hardware_configs[i]; }
__declspec(dllexport) int pkm_max_enable_mask(void) { return max_enable_mask; }
__declspec(dllexport) int pkm_axis_writes(void) { return axis_writes; }
__declspec(dllexport) int pkm_unsafe_restore(void) { return unsafe_restore; }
__declspec(dllexport) void pkm_fail_arm_state(int n) { fail_arm_state=n; }
__declspec(dllexport) void pkm_refuse_stop(int n) { refuse_stop=n; }
__declspec(dllexport) void pkm_fail_axis_set(int n) { fail_axis_set=n; }
__declspec(dllexport) void pkm_stop_power(int n) { active->PEv2.AxisEnabledStatesMask=(uint8_t)n; }
__declspec(dllexport) void pkm_extra_position(int n) { active->PEv2.CurrentPosition[7]=n; }
__declspec(dllexport) int pkm_event(int n) { return events[n]; }
__declspec(dllexport) int pkm_event_count(void) { return event_count; }
__declspec(dllexport) void pkm_fail_event(int n) { failure_event=n; }
__declspec(dllexport) int pkm_oc(void) { return hardware_oc; }
__declspec(dllexport) int pkm_relay(void) { return hardware_relay; }
__declspec(dllexport) uint32_t pkm_pwm_value(int channel) { return hardware_pwm_duty[channel]; }
__declspec(dllexport) int pkm_gpio_value(int pin) { return active->Pins[pin-1].DigitalValueGet; }
__declspec(dllexport) void pkm_outputs(int relay,int oc) { hardware_relay=(uint8_t)relay; hardware_oc=(uint8_t)oc; }
__declspec(dllexport) void pkm_emergency_pin(int n) { active->PEv2.EmergencyInputPin=(uint8_t)n; }
__declspec(dllexport) void pkm_emergency_polarity(int n) { active->PEv2.EmergencySwitchPolarity=(uint8_t)n; }
__declspec(dllexport) void pkm_gpio(int pin,int mode,int value) {
    active->Pins[pin-1].PinFunction=(uint8_t)mode;
    active->Pins[pin-1].DigitalValueGet=(uint8_t)value;
}
__declspec(dllexport) void pkm_error_input(int n) { active->PEv2.ErrorInputStatus=(uint8_t)n; }
__declspec(dllexport) void pkm_misc_input(int n) { active->PEv2.MiscInputStatus=(uint8_t)n; }
__declspec(dllexport) void pkm_axis_state(int axis,int n) { active->PEv2.AxesState[axis]=(uint8_t)n; }
__declspec(dllexport) void pkm_soft_limit(int n) { active->PEv2.SoftLimitStatus=(uint8_t)n; }
__declspec(dllexport) void pkm_submit_delay(int n) { submit_delay=n; }
/* The reply to the index-th motion packet from now arrives ms late (the packet itself arrived). */
__declspec(dllexport) void pkm_submit_delay_at(int index,int ms) { delay_at=index; delay_once_ms=ms; }
__declspec(dllexport) void pkm_fail_after_accept(int n) { fail_after_accept=n; }
__declspec(dllexport) void pkm_fail_status(int n) { fail_status=n; }
/* The next n status reads get no reply; later ones answer again (one late packet). */
__declspec(dllexport) void pkm_fail_status_once(int n) { fail_status_once=n; }
__declspec(dllexport) int pkm_status_reads(void) { return status_reads; }
__declspec(dllexport) uint32_t pkm_status_timeout_at(int i) { return i>=0 && i<status_reads && i<4096?status_timeouts[i]:0; }
__declspec(dllexport) uint32_t pkm_timeout(void) { return active?active->socketTimeout:0; }
__declspec(dllexport) void pkm_minimum_read_timeout(uint32_t n) { minimum_read_timeout=n; }
__declspec(dllexport) uint32_t pkm_submit_timeout(void) { return submit_timeout; }
__declspec(dllexport) int pkm_command_timeout_violations(void) { return command_timeout_violations; }
__declspec(dllexport) int pkm_retry_violations(void) { return retry_violations; }
__declspec(dllexport) int pkm_enqueued(void) { return enqueued_total; }
__declspec(dllexport) int pkm_consumed(void) { return consumed_total; }
__declspec(dllexport) int pkm_queued(void) { advance_device(active); return queue_count; }
__declspec(dllexport) void pkm_buffered_mode(int capacity) {
    queue_capacity=(capacity>=1 && capacity<=128)?capacity:0;
    queue_count=queue_head=enqueued_total=consumed_total=0;
    queue_time=last_contact=mock_us();
    if(queue_capacity) active->PEv2.info.bufferDepth=(uint8_t)queue_capacity;
}
__declspec(dllexport) void pkm_soft_range(int axis,int minimum,int maximum) {
    active->PEv2.SoftLimitMinimum[axis]=minimum; active->PEv2.SoftLimitMaximum[axis]=maximum;
}
__declspec(dllexport) void pkm_counter_on_stop(int n) { change_counter_on_stop=n; }
__declspec(dllexport) void pkm_pwm(int channel,int enabled,int duty,int period) {
    hardware_pwm_enabled[channel]=(uint8_t)enabled; hardware_pwm_duty[channel]=(uint32_t)duty;
    hardware_pwm_period=(uint32_t)period;
}
__declspec(dllexport) void pkm_failsafe_bits(int n) { hardware_failsafe.bFailSafePeripherals=(uint8_t)n; }
__declspec(dllexport) void pkm_probe_setup(int pin,int active_low,int trigger_after,int overshoot,int delay_ms) {
    probe_pin=pin; probe_active_low=active_low; probe_trigger_after=trigger_after;
    probe_overshoot=overshoot; probe_delay_ms=delay_ms;
    active->Pins[pin-1].PinFunction=PK_PinCap_digitalInput;
    active->Pins[pin-1].DigitalValueGet=(uint8_t)active_low;
}
__declspec(dllexport) void pkm_probe_level(int level) { active->Pins[probe_pin-1].DigitalValueGet=(uint8_t)level; }
__declspec(dllexport) void pkm_probe_open_on_finish(int n) { probe_open_on_finish=n; }
__declspec(dllexport) int pkm_probe_polarity(void) { return probe_polarity; }
__declspec(dllexport) void pkm_probe_pin_function(int fn) { active->Pins[probe_pin-1].PinFunction=(uint8_t)fn; }
__declspec(dllexport) void pkm_probe_status_mask(int n) { probe_status_mask=n; }
__declspec(dllexport) void pkm_probe_never_complete(int n) { probe_never_complete=n; }
__declspec(dllexport) void pkm_probe_input_failure(int n) { probe_input_failure=n; }
__declspec(dllexport) void pkm_probe_latch_error(int axis,int delta) { probe_latch_axis=axis; probe_latch_delta=delta; }
__declspec(dllexport) int pkm_probe_discarded(void) { return probe_discarded; }
__declspec(dllexport) int pkm_probe_leftovers_at_finish(void) { return probe_leftovers_at_finish; }
__declspec(dllexport) void pkm_safe_io(int byte,int value) { hardware_failsafe.bFailSafeIO[byte]=(uint8_t)value; }
__declspec(dllexport) void pkm_safe_pwm(int channel,int value) { hardware_failsafe.bFailSafePWM[channel]=(uint8_t)value; }
__declspec(dllexport) void pkm_safe_poext(int byte,int value) { hardware_failsafe.bFailSafePoExtBus[byte]=(uint8_t)value; }
__declspec(dllexport) void pkm_prepare_fixture(void) {
    memset(hardware_pwm_enabled,0,sizeof(hardware_pwm_enabled));
    memset(hardware_pwm_duty,0,sizeof(hardware_pwm_duty));
    memset(&hardware_failsafe,0,sizeof(hardware_failsafe));
    active->PEv2.EmergencyInputPin=0;
    hardware_pwm_period=2500; /* User snapshot: 25 MHz / 2500 = 10 kHz before Prepare. */
    hardware_relay=0x5A; hardware_oc=0xA4;
}

static sPoKeysDevice *make_device(int connection) {
    int i; sPoKeysDevice *d=(sPoKeysDevice *)calloc(1,sizeof(*d));
    d->connectionType=connection; d->DeviceData.SerialNumber=mock_serial;
    d->DeviceData.DeviceType=PK_DeviceID_PoKeys57CNC;
    d->info.iPinCount=55; d->info.iPWMCount=6; d->info.iPulseEnginev2=1; d->info.PWMinternalFrequency=25000000;
    d->Pins=calloc(55,sizeof(sPoKeysPinData));
    d->PWM.PWMenabledChannels=calloc(6,1); d->PWM.PWMpinIDs=calloc(6,1); d->PWM.PWMduty=calloc(6,4);
    d->PWM.PWMperiod=1250; d->PWM.PWMenabledChannels[2]=1;
    for(i=0;i<6;i++) d->PWM.PWMpinIDs[i]=(uint8_t)(22-i);
    d->Pins[4].PinFunction=PK_PinCap_digitalOutput; d->Pins[5].PinFunction=PK_PinCap_digitalOutput;
    d->PEv2.PulseEngineEnabled=3; d->PEv2.PulseEngineActivated=1;
    d->PEv2.info.nrOfAxes=8; d->PEv2.info.maxPulseFrequency=125;
    d->PEv2.info.slotTiming=10; d->PEv2.info.bufferDepth=128;
    d->PEv2.EmergencyInputPin=52;
    d->PEv2.ErrorInputStatus=255; /* Raw high levels are not eight normalized faults. */
    for(i=0;i<8;i++) {
        hardware_configs[i]=original_configs[i]=PK_AC_ENABLED;
        d->PEv2.AxesConfig[i]=PK_AC_ENABLED; d->PEv2.MaxSpeed[i]=100;
    }
    d->failsafeSettings.bFailSafeEnabled=2; d->failsafeSettings.bFailSafePeripherals=13;
    memset(hardware_pwm_enabled,0,sizeof(hardware_pwm_enabled)); hardware_pwm_enabled[2]=1;
    memset(hardware_pwm_duty,0,sizeof(hardware_pwm_duty)); hardware_pwm_period=1250;
    hardware_failsafe=d->failsafeSettings; hardware_relay=hardware_oc=0;
    active=d; return d;
}

int32_t PK_EnumerateNetworkDevices(sPoKeysNetworkDeviceSummary *d,uint32_t timeout) {
    (void)timeout; memset(d,0,sizeof(*d)); d->SerialNumber=mock_serial;
    d->IPaddress[0]=192; d->IPaddress[1]=168; d->IPaddress[2]=1; d->IPaddress[3]=2; d->DHCP=1; return 1;
}
sPoKeysDevice *PK_ConnectToNetworkDevice(sPoKeysNetworkDeviceSummary *d) { (void)d; return make_device(1); }
sPoKeysDevice *PK_ConnectToDeviceWSerial(uint32_t serial,uint32_t network) { (void)serial; (void)network; return make_device(0); }
void PK_SetEthernetRetryCountAndTimeout(sPoKeysDevice *d,uint32_t a,uint32_t b,uint32_t c) { d->sendRetries=a; d->readRetries=b; d->socketTimeout=c; }
void PK_DisconnectDevice(sPoKeysDevice *d) { free(d->Encoders);free(d->Pins);free(d->PWM.PWMenabledChannels);free(d->PWM.PWMpinIDs);free(d->PWM.PWMduty);free(d);active=0; }
int32_t PK_PEv2_StatusGet(sPoKeysDevice *d) {
    restore_scan(d);
    transport_diagnostic="tcp stage=mock_status";
    if(status_reads<4096) status_timeouts[status_reads]=d->socketTimeout;
    if(d->sendRetries || d->readRetries) retry_violations++;
    status_reads++;
    if(fail_status || d->socketTimeout<minimum_read_timeout) { advance_device(d); return -10; }
    if(fail_status_once>0) { fail_status_once--; advance_device(d); return -10; }
    contact(d); return 0;
}
static int configuration_read_budget(sPoKeysDevice *d) {
    if(d->sendRetries || d->readRetries) retry_violations++;
    return d->socketTimeout<minimum_read_timeout ? PK_ERR_TRANSFER : PK_OK;
}
int32_t PK_PEv2_AdditionalParametersGet(sPoKeysDevice *d) { return configuration_read_budget(d); }
int32_t PK_PEv2_BacklashCompensationSettings_Get(sPoKeysDevice *d) {
    backlash_reads++; return backlash_fail ? PK_ERR_TRANSFER : configuration_read_budget(d);
}
__declspec(dllexport) int pkm_backlash_reads(void) { return backlash_reads; }
__declspec(dllexport) void pkm_backlash(int enabled,int half_width,int offset,int fail) {
    active->PEv2.BacklashCompensationEnabled=(uint8_t)enabled;
    active->PEv2.BacklashCompensationMaxSpeed=30;
    active->PEv2.BacklashWidth[0]=(uint16_t)half_width;
    active->PEv2.BacklashAcceleration[0]=4;
    active->PEv2.BacklashRegister[0]=(int16_t)offset;
    backlash_fail=fail;
}
int32_t PK_PEv2_AdditionalParametersSet(sPoKeysDevice *d) { (void)d;return record(13); }
__declspec(dllexport) void pkm_setup_sentinels(void) {
    active->PEv2.PulseEngineEnabled|=128;
    active->PEv2.ChargePumpEnabled=1;
    active->PEv2.PulseEngineBufferSize=64;
}
__declspec(dllexport) int pkm_setup_value(int i) { return i>=0 && i<6 ? last_setup[i] : -1; }
int32_t PK_PEv2_PulseEngineSetup(sPoKeysDevice *d) {
    last_setup[0]=d->PEv2.PulseEngineEnabled;
    last_setup[1]=d->PEv2.ChargePumpEnabled;
    last_setup[2]=d->PEv2.PulseGeneratorType;
    last_setup[3]=d->PEv2.PulseEngineBufferSize;
    last_setup[4]=d->PEv2.EmergencySwitchPolarity;
    last_setup[5]=d->PEv2.AxisEnabledStatesMask;
    return record(16);
}
int32_t PK_PEv2_AxisConfigurationGet(sPoKeysDevice *d) { d->PEv2.AxesConfig[d->PEv2.param1]=(uint8_t)hardware_configs[d->PEv2.param1];return configuration_read_budget(d); }
int32_t PK_PEv2_AxisConfigurationSet(sPoKeysDevice *d) {
    int i=d->PEv2.param1, c=d->PEv2.AxesConfig[i];
    command_budget(d);
    axis_writes++; writes++;
    if(c==original_configs[i] && d->PEv2.PulseEngineState!=PK_PEState_peSTOPPED) unsafe_restore++;
    hardware_configs[i]=c;
    if(fail_axis_set==axis_writes) return -10;
    return 0;
}
int32_t PK_FailsafeSettingsGet(sPoKeysDevice *d) { d->failsafeSettings=hardware_failsafe;return configuration_read_budget(d); }
int32_t PK_FailsafeSettingsSet(sPoKeysDevice *d) {
    hardware_failsafe=d->failsafeSettings;
    return record(hardware_failsafe.bFailSafeEnabled?6:5);
}
int32_t PK_PinConfigurationGet(sPoKeysDevice *d) { restore_scan(d);return configuration_read_budget(d); }
int32_t PK_PinConfigurationSet(sPoKeysDevice *d) {
    int r=record(12);
    if(settings_readback_mismatch) {d->Pins[9].PinFunction=0;settings_readback_mismatch=0;}
    return r;
}
int32_t PK_CheckPinCapability(sPoKeysDevice *d,uint32_t pin,ePK_AllPinCap cap) {
    (void)d;
    return pin<55 && (cap==PK_AllPinCap_digitalInput || cap==PK_AllPinCap_digitalOutput ||
                      cap==PK_AllPinCap_analogInput || cap==PK_AllPinCap_digitalCounter);
}
int32_t PK_EncoderConfigurationGet(sPoKeysDevice *d) { return d->info.iBasicEncoderCount?configuration_read_budget(d):PK_ERR_NOT_SUPPORTED; }
int32_t PK_EncoderConfigurationSet(sPoKeysDevice *d) { (void)d;return record(14); }
int32_t PK_MatrixKBConfigurationGet(sPoKeysDevice *d) { return d->info.iMatrixKeyboard?configuration_read_budget(d):PK_ERR_NOT_SUPPORTED; }
__declspec(dllexport) void pkm_matrix_dimensions(int rows,int columns,int enabled) {
    active->matrixKB.matrixKBheight=(uint8_t)rows;
    active->matrixKB.matrixKBwidth=(uint8_t)columns;
    active->matrixKB.matrixKBconfiguration=(uint8_t)enabled;
}
int32_t PK_MatrixKBConfigurationSet(sPoKeysDevice *d) { (void)d;return record(15); }
int32_t PK_DigitalIOGet(sPoKeysDevice *d) {
    /* Mock stores physical pin levels. SDK returns configured/inverted levels. */
    uint32_t i;
    restore_scan(d);
    for(i=0;i<d->info.iPinCount;i++) {
        physical_before_scan[i]=d->Pins[i].DigitalValueGet;
        d->Pins[i].DigitalValueGet^=(d->Pins[i].PinFunction&128u)!=0;
    }
    digital_scan_cached=1;
    return 0;
}
int32_t PK_PWMConfigurationGet(sPoKeysDevice *d) {
    memcpy(d->PWM.PWMduty,hardware_pwm_duty,sizeof(hardware_pwm_duty));
    memcpy(d->PWM.PWMenabledChannels,hardware_pwm_enabled,6); d->PWM.PWMperiod=hardware_pwm_period;return configuration_read_budget(d);
}
int32_t PK_PWMUpdate(sPoKeysDevice *d) {
    memcpy(hardware_pwm_duty,d->PWM.PWMduty,sizeof(hardware_pwm_duty));return record(2);
}
int32_t PK_PWMConfigurationSet(sPoKeysDevice *d) {
    memcpy(hardware_pwm_duty,d->PWM.PWMduty,sizeof(hardware_pwm_duty));
    memcpy(hardware_pwm_enabled,d->PWM.PWMenabledChannels,6);hardware_pwm_period=d->PWM.PWMperiod;
    return record(4);
}
int32_t PK_DigitalIOSetSingle(sPoKeysDevice *d,uint8_t pin,uint8_t value) { d->Pins[pin].DigitalValueGet=value;return record(7); }
int32_t PK_DigitalIOGetSingle(sPoKeysDevice *d,uint8_t pin,uint8_t *value) {
    restore_scan(d);
    contact(d); if(probe_input_failure && pin==probe_pin-1) return -10;
    *value=d->Pins[pin].DigitalValueGet^((d->Pins[pin].PinFunction&PK_PinCap_invertPin)!=0);return 0;
}
int32_t PK_PEv2_ExternalOutputsGet(sPoKeysDevice *d) {
    d->PEv2.ExternalRelayOutputs=hardware_relay;d->PEv2.ExternalOCOutputs=hardware_oc;return configuration_read_budget(d);
}
int32_t PK_PEv2_ExternalOutputsSet(sPoKeysDevice *d) {
    hardware_relay=d->PEv2.ExternalRelayOutputs;hardware_oc=d->PEv2.ExternalOCOutputs;return record(1);
}
int32_t PK_PEv2_BufferClear(sPoKeysDevice *d) {
    contact(d);
    if(d->PEv2.PulseEngineState==PK_PEState_peHYBRIDPROBE_COMPLETE) probe_discarded+=queue_count;
    queue_count=queue_head=0; return record(8);
}
int32_t PK_PEv2_ProbingHybridStart(sPoKeysDevice *d) {
    int r=record(10);
    if(r) return r;
    if(d->PEv2.PulseEngineState!=PK_PEState_peRUNNING || d->PEv2.ProbeInput!=probe_pin+8 ||
       d->PEv2.ProbeInputPolarity>1) return -10;
    probe_polarity=d->PEv2.ProbeInputPolarity;
    probe_capture=1; probe_start_z=d->PEv2.CurrentPosition[2];
    memcpy(probe_latched,d->PEv2.CurrentPosition,sizeof(probe_latched));
    return 0;
}
int32_t PK_PEv2_ProbingFinish(sPoKeysDevice *d) {
    int r=record(11);
    if(r) return r;
    if(d->PEv2.PulseEngineState!=PK_PEState_peHYBRIDPROBE_COMPLETE) return -10;
    memcpy(d->PEv2.ProbePosition,probe_latched,sizeof(probe_latched));
    if(probe_latch_axis>=0 && probe_latch_axis<8) d->PEv2.ProbePosition[probe_latch_axis]+=probe_latch_delta;
    d->PEv2.ProbeStatus=(uint8_t)probe_status_mask;
    if(probe_open_on_finish) d->Pins[probe_pin-1].DigitalValueGet=(uint8_t)probe_active_low;
    probe_leftovers_at_finish=queue_count;
    /* Deliberately restore RUNNING to test that the adapter cleared all
       remaining approach slots before Finish could expose them again. */
    d->PEv2.PulseEngineState=PK_PEState_peRUNNING; probe_capture=0; return 0;
}
int32_t PK_PEv2_ProbingFinishSimple(sPoKeysDevice *d) {
    int r=record(12); (void)d; probe_capture=0; return r;
}
int32_t PK_PEv2_SyncedPWMSetup(sPoKeysDevice *d,uint8_t on,uint8_t axis,uint8_t channel) { command_budget(d);(void)on;(void)axis;(void)channel;writes++;return 0; }
int32_t PK_PEv2_SyncOutputsSetup(sPoKeysDevice *d) { command_budget(d);writes++;return 0; }
int32_t PK_PEv2_PulseEngineStateSet(sPoKeysDevice *d) {
    int i, mask=0;
    record(d->PEv2.PulseEngineStateSetup==PK_PEState_peRUNNING?9:3);
    if(d->PEv2.PulseEngineStateSetup==PK_PEState_peSTOPPED && refuse_stop) return -10;
    if(d->PEv2.PulseEngineStateSetup==PK_PEState_peRUNNING) {
        for(i=0;i<(d->PEv2.PulseEngineEnabled&15);i++)
            if((hardware_configs[i]&PK_AC_ENABLED) &&
               (!(hardware_configs[i]&PK_AC_ENABLED_MASKED) || (d->PEv2.AxisEnabledMask&(1<<i)))) mask|=1<<i;
        max_enable_mask|=mask;
        if(fail_arm_state) return -10;
    }
    if(d->PEv2.PulseEngineStateSetup==PK_PEState_peSTOPPED) d->PEv2.CurrentPosition[0]+=change_counter_on_stop;
    d->PEv2.PulseEngineState=d->PEv2.PulseEngineStateSetup;return 0;
}
static int32_t fill(sPoKeysDevice *d) {
    int i,j,n=accepted_override<0?d->PEv2.newMotionBufferEntries:accepted_override;
    int axes=d->PEv2.PulseEngineEnabled&15;
    int32_t (*probe)(void *)=motion_cancel_probe;
    void *user=motion_cancel_user;
    motion_cancel_probe=NULL; motion_cancel_user=NULL;
    if(probe && probe(user)) { motion_wait_outcome=2; return -10; }
    motion_wait_outcome=1;
    command_budget(d); submit_timeout=d->socketTimeout;
    submits++;
    if(fail_submit) {
        transport_diagnostic="tcp stage=mock_motion_timeout us=19399 rx_us=19390 bytes=0 tx=1/512 sel=1/0 recv=0/0 wsa=0 cmd=b0/00";
        return -10;
    }
    contact(d);
    if(queue_capacity && n<=d->PEv2.newMotionBufferEntries && n>queue_capacity-queue_count)
        n=queue_capacity-queue_count;
    memcpy(last_words,d->PEv2.MotionBuffer,sizeof(last_words));
    d->PEv2.motionBufferEntriesAccepted=(uint8_t)n;
    if(n<=d->PEv2.newMotionBufferEntries) for(i=0;i<n;i++) {
        if(queue_capacity) memset(queued[(queue_head+queue_count)%128],0,sizeof(queued[0]));
        for(j=0;j<axes;j++) {
            uint16_t w=last_words[i*axes+j];
            int32_t v=(w&0x8000)?-(int)(w&0x7fff):(int)w;
            if(queue_capacity) queued[(queue_head+queue_count)%128][j]=v;
            else if(!bad_position) d->PEv2.CurrentPosition[j]+=v;
        }
        if(queue_capacity) queue_count++;
        enqueued_total++;
    }
    if(delay_at==0) {
        /* Measure real time: Sleep(1) can last about 15 ms at the default timer resolution. */
        const uint64_t until=mock_us()+(uint64_t)delay_once_ms*1000u;
        while(mock_us()<until) {
            if(probe && probe(user)) { motion_wait_outcome|=2; delay_at=-1; return -10; }
            Sleep(1);
        }
    }
    if(delay_at>=0) delay_at--;
    if(submit_delay) for(i=0;i<submit_delay;i++) {
        if(probe && probe(user)) { motion_wait_outcome|=2; return -10; }
        Sleep(1);
    }
    advance_device(d);
    if(fail_after_accept) {
        transport_diagnostic="tcp stage=mock_motion_lost_ack bytes=0 tx=1/512";
        return -10;
    }
    return 0;
}
int32_t PK_PEv2_BufferFill_16(sPoKeysDevice *d) { return fill(d); }
int32_t PK_PEv2_BufferFillLarge_16(sPoKeysDevice *d) { return fill(d); }
