"""Build the x64 PoKeys DLLs with MSVC, without contacting any controller.

The official source remains unchanged in vendor/. Tiny reviewed transport fixes
are applied to copies in native/build/pokeys, with replacement counts asserted.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
VENDOR = ROOT / "third_party" / "pokeyslib"
BUILD = ROOT / "native" / "build" / "pokeys"
BIN = ROOT / "native" / "bin"


def replace_exact(source: str, old: str, new: str, count: int) -> str:
    actual = source.count(old)
    if actual != count:
        raise RuntimeError(f"Vendor source changed: expected {count} copies of {old!r}, found {actual}")
    return source.replace(old, new)


TCP_SOCKET_POLICY = r'''
/* A controller request must not wait for unrelated small writes to coalesce.
   This is a per-connection TCP policy, not a system-wide network setting. */
#ifdef WIN32
static __declspec(thread) char PK_ConnectionDiagnostic[192];
#else
#include <errno.h>
#include <netinet/tcp.h>
static _Thread_local char PK_ConnectionDiagnostic[192];
#endif
POKEYSDECL int32_t PK_GetEthernetConnectionDiagnostic(char *output,uint32_t capacity)
{
    if (!output || !capacity) return 0;
    snprintf(output,capacity,"%s",PK_ConnectionDiagnostic);
    return PK_ConnectionDiagnostic[0]!=0;
}
static int PK_ConfigureEthernetSocket(sPoKeysDevice *device)
{
    int one=1, value=0, result;
#ifdef WIN32
    int length=sizeof(value);
#else
    socklen_t length=sizeof(value);
#endif
    if (device->connectionParam!=PK_ConnectionParam_TCP) return 1;
#ifdef WIN32
    result=setsockopt((SOCKET)device->devHandle,IPPROTO_TCP,TCP_NODELAY,(const char *)&one,sizeof(one));
#else
    result=setsockopt(*(int *)device->devHandle,IPPROTO_TCP,TCP_NODELAY,&one,sizeof(one));
#endif
    if (result!=0) {
        snprintf(PK_ConnectionDiagnostic,sizeof(PK_ConnectionDiagnostic),
            "PoKeys TCP_NODELAY enable failed (setsockopt error=%d)",
#ifdef WIN32
            WSAGetLastError()
#else
            errno
#endif
        );
        return 0;
    }
#ifdef WIN32
    result=getsockopt((SOCKET)device->devHandle,IPPROTO_TCP,TCP_NODELAY,(char *)&value,&length);
#else
    result=getsockopt(*(int *)device->devHandle,IPPROTO_TCP,TCP_NODELAY,&value,&length);
#endif
    if (result!=0) {
        snprintf(PK_ConnectionDiagnostic,sizeof(PK_ConnectionDiagnostic),
            "PoKeys TCP_NODELAY verification failed (getsockopt error=%d)",
#ifdef WIN32
            WSAGetLastError()
#else
            errno
#endif
        );
        return 0;
    }
    /* Winsock providers may return Boolean options as one byte. value was
       zero-initialized, so accept that or the full int, never a false value. */
    if ((length!=1 && length!=sizeof(value)) || value!=1) {
        snprintf(PK_ConnectionDiagnostic,sizeof(PK_ConnectionDiagnostic),
            "PoKeys TCP_NODELAY readback mismatch (expected=1 actual=%d bytes=%u)",value,(unsigned)length);
        return 0;
    }
    return 1;
}
'''


TCP_RESPONSE_READER = r'''
/* A TCP read may return any positive prefix. Assemble exactly one response,
   without sending again, under one monotonic deadline for all fragments. */
#ifndef WIN32
#include <time.h>
#include <errno.h>
#endif
static uint64_t PK_TransportMicroseconds(void)
{
#ifdef WIN32
    LARGE_INTEGER counter, frequency;
    QueryPerformanceCounter(&counter);
    QueryPerformanceFrequency(&frequency);
    return (uint64_t)(counter.QuadPart / frequency.QuadPart) * 1000000u +
        (uint64_t)(counter.QuadPart % frequency.QuadPart) * 1000000u / (uint64_t)frequency.QuadPart;
#else
    struct timespec value;
    clock_gettime(CLOCK_MONOTONIC, &value);
    return (uint64_t)value.tv_sec * 1000000u + (uint64_t)value.tv_nsec / 1000u;
#endif
}

/* Thread-local diagnostics. The bridge reads these before Stop cleanup performs
   another transfer. No file/network logging or request replay. */
typedef struct {
    sPoKeysDevice *device;
    const char *stage;
    uint64_t started_us, receive_started_us, elapsed_us, receive_us;
    int bytes, send_calls, send_result, select_calls, recv_calls, select_result, recv_result, error;
    int idle_final_read, motion_final_read;
    uint64_t motion_ready_deadline;
    int32_t (*cancel_probe)(void *);
    void *cancel_user;
    uint32_t outcome, stale_frames;
    int tcp_info_attempted;
    char tcp_info[320];
} sPKTransportDiagnostic;
#ifdef WIN32
static __declspec(thread) sPKTransportDiagnostic PK_TransportDiagnostic;
#else
static _Thread_local sPKTransportDiagnostic PK_TransportDiagnostic;
#endif
/* One-shot, owner-thread motion wait. No send retry or borrowed new motion. */
#ifdef WIN32
static __declspec(thread) sPoKeysDevice *PK_MotionReadyDevice;
static __declspec(thread) uint64_t PK_MotionReadyDeadline;
static __declspec(thread) int32_t (*PK_MotionCancelProbe)(void *);
static __declspec(thread) void *PK_MotionCancelUser;
#else
static _Thread_local sPoKeysDevice *PK_MotionReadyDevice;
static _Thread_local uint64_t PK_MotionReadyDeadline;
static _Thread_local int32_t (*PK_MotionCancelProbe)(void *);
static _Thread_local void *PK_MotionCancelUser;
#endif
/* One serialized controller per owner thread. Prefixes outlive a canceled
   request; never throw away bytes and search for a header inside payload. */
typedef struct {
    sPoKeysDevice *device;
    void *handle;
    uint8_t prefix[64], retired_id[16], retired_command[16];
    uint32_t prefix_size, retired_count;
    uint8_t active_id, active_command;
    int active, poisoned;
} sPKReceiveState;
#ifdef WIN32
static __declspec(thread) sPKReceiveState PK_ReceiveState;
#else
static _Thread_local sPKReceiveState PK_ReceiveState;
#endif
POKEYSDECL void PK_ResetEthernetReceiveState(sPoKeysDevice *device)
{
    if (!device || PK_ReceiveState.device == device) memset(&PK_ReceiveState, 0, sizeof(PK_ReceiveState));
}
POKEYSDECL void PK_SetEthernetMotionReadyDeadline(sPoKeysDevice *device, uint64_t deadline)
{
    PK_MotionReadyDevice = device;
    PK_MotionReadyDeadline = deadline;
    PK_MotionCancelProbe = NULL; PK_MotionCancelUser = NULL;
}
POKEYSDECL void PK_SetEthernetMotionWait(sPoKeysDevice *device, uint64_t deadline,
    int32_t (*probe)(void *), void *user)
{
    PK_SetEthernetMotionReadyDeadline(device, deadline);
    PK_MotionCancelProbe = probe; PK_MotionCancelUser = user;
}
POKEYSDECL uint32_t PK_GetEthernetWaitOutcome(sPoKeysDevice *device)
{
    return PK_TransportDiagnostic.device == device ? PK_TransportDiagnostic.outcome : 0;
}
static int PK_TransportSocketError(void)
{
#ifdef WIN32
    return WSAGetLastError();
#else
    return errno;
#endif
}
static void PK_TransportBegin(sPoKeysDevice *device)
{
    memset(&PK_TransportDiagnostic, 0, sizeof(PK_TransportDiagnostic));
    PK_TransportDiagnostic.device = device;
    PK_TransportDiagnostic.stage = "send";
    PK_TransportDiagnostic.started_us = PK_TransportMicroseconds();
    if (PK_MotionReadyDevice == device && device->connectionParam == PK_ConnectionParam_TCP &&
        device->sendRetries == 0 && device->readRetries == 0 && device->request[1] == 0xB0) {
        PK_TransportDiagnostic.motion_ready_deadline = PK_MotionReadyDeadline;
        PK_TransportDiagnostic.cancel_probe = PK_MotionCancelProbe;
        PK_TransportDiagnostic.cancel_user = PK_MotionCancelUser;
    }
    PK_MotionReadyDevice = NULL;
    PK_MotionReadyDeadline = 0;
    PK_MotionCancelProbe = NULL; PK_MotionCancelUser = NULL;
    if (PK_ReceiveState.device != device || PK_ReceiveState.handle != device->devHandle) {
        memset(&PK_ReceiveState, 0, sizeof(PK_ReceiveState));
        PK_ReceiveState.device = device; PK_ReceiveState.handle = device->devHandle;
    }
}
static void PK_CaptureTcpFailure(sPKTransportDiagnostic *d)
{
    if (d->tcp_info_attempted) return;
    d->tcp_info_attempted=1;
    if (d->device->connectionParam!=PK_ConnectionParam_TCP) {
        snprintf(d->tcp_info,sizeof(d->tcp_info)," tcp_info=unavailable(non_tcp)");
        return;
    }
#if defined(WIN32) && defined(SIO_TCP_INFO) && !defined(PK_NO_TCP_INFO)
    {
        TCP_INFO_v0 info;
        DWORD version=0, bytes=0;
        int result, error;
        uint64_t started=PK_TransportMicroseconds(), elapsed;
        memset(&info,0,sizeof(info));
        /* One local fixed-size statistics query, no retry, socket read/write,
           asynchronous callback or controller command. Never on success or Stop
           cancellation. Capture before the bridge sends cleanup commands. */
        result=WSAIoctl((SOCKET)d->device->devHandle,SIO_TCP_INFO,&version,sizeof(version),
            &info,sizeof(info),&bytes,NULL,NULL);
        error=result==0?0:WSAGetLastError();
        elapsed=PK_TransportMicroseconds()-started;
        if (result==0 && bytes==sizeof(info))
            snprintf(d->tcp_info,sizeof(d->tcp_info),
                " tcp_info=ok info_us=%llu tcp_state=%u mss=%lu rtt_us=%lu inflight=%lu sndwnd=%lu retrans=%lu rto=%lu out=%llu in=%llu",
                (unsigned long long)elapsed,(unsigned)info.State,info.Mss,info.RttUs,
                info.BytesInFlight,info.SndWnd,info.BytesRetrans,info.TimeoutEpisodes,
                (unsigned long long)info.BytesOut,(unsigned long long)info.BytesIn);
        else
            snprintf(d->tcp_info,sizeof(d->tcp_info),
                " tcp_info=unavailable(os) info_error=%d info_bytes=%lu info_us=%llu",
                error,bytes,(unsigned long long)elapsed);
    }
#else
    snprintf(d->tcp_info,sizeof(d->tcp_info)," tcp_info=unavailable(sdk)");
#endif
}
static void PK_TransportRecord(const char *stage, int error)
{
    uint64_t now = PK_TransportMicroseconds();
    PK_TransportDiagnostic.stage = stage;
    PK_TransportDiagnostic.error = error;
    PK_TransportDiagnostic.elapsed_us = now - PK_TransportDiagnostic.started_us;
    PK_TransportDiagnostic.receive_us = PK_TransportDiagnostic.receive_started_us ?
        now - PK_TransportDiagnostic.receive_started_us : 0;
    if (strcmp(stage,"ok") && strcmp(stage,"cancelled"))
        PK_CaptureTcpFailure(&PK_TransportDiagnostic);
}
POKEYSDECL int32_t PK_GetEthernetDiagnostic(sPoKeysDevice *device, char *output, uint32_t capacity)
{
    sPKTransportDiagnostic *d = &PK_TransportDiagnostic;
    int header = -1, id = -1, checksum = -1, expected_checksum = -1, echo = -1;
    const char *stage;
    if (!output || !capacity || d->device != device || !d->stage) return 0;
    stage = d->stage;
    if (d->bytes >= 1) header = device->response[0];
    if (d->bytes >= 7) id = device->response[6];
    if (d->bytes >= 8) { checksum = device->response[7]; expected_checksum = getChecksum(device->response); }
    if (d->bytes == 64) echo = device->response[63];
    if (!strcmp(stage, "ok") && device->request[1] == 0x85 && device->request[2] == 0 &&
        echo != (uint8_t)(device->request[3] + 0x5A)) stage = "status_echo";
    snprintf(output, capacity,
        "tcp stage=%s us=%llu rx_us=%llu bytes=%d tx=%d/%d sel=%d/%d recv=%d/%d wsa=%d cmd=%02x/%02x hdr=%d id=%u/%d crc=%d/%d echo=%d/%u idle_final=%d motion_final=%d outcome=%u stale=%u%s",
        stage, (unsigned long long)d->elapsed_us, (unsigned long long)d->receive_us,
        d->bytes, d->send_calls, d->send_result, d->select_calls, d->select_result, d->recv_calls, d->recv_result,
        d->error, device->request[1], device->request[2], header, device->requestID, id,
        checksum, expected_checksum, echo, (uint8_t)(device->request[3] + 0x5A), d->idle_final_read, d->motion_final_read,
        d->outcome, d->stale_frames, d->tcp_info);
    return 1;
}

static int PK_IsIdleStatusTransfer(const sPoKeysDevice *device)
{
    /* The bridge assigns 100 ms only to known idle status reads and restores
       20 ms before any other I/O. Do not extend motion, UDP or retrying calls. */
    return device->socketTimeout == 100 && device->connectionParam == PK_ConnectionParam_TCP &&
        device->sendRetries == 0 && device->readRetries == 0 &&
        device->request[1] == 0x85 && device->request[2] == 0;
}
static int PK_IdleStatusOverAge(const sPoKeysDevice *device, uint64_t now)
{
    return PK_IsIdleStatusTransfer(device) && now - PK_TransportDiagnostic.started_us >= 150000u;
}
static int PK_MotionReadyOverAge(uint64_t now)
{
    return PK_TransportDiagnostic.motion_ready_deadline &&
        now >= PK_TransportDiagnostic.motion_ready_deadline;
}

static void PK_PoisonEthernet(sPoKeysDevice *device)
{
    PK_ReceiveState.poisoned = 1;
    PK_TransportDiagnostic.outcome |= 4u;
    if (device->connectionParam != PK_ConnectionParam_TCP) return;
#ifdef WIN32
    shutdown((SOCKET)device->devHandle, 2 /* both directions; legacy winsock.h */);
#else
    shutdown(*(int *)device->devHandle, SHUT_RDWR);
#endif
}
static int PK_WaitCancelled(void)
{
    if (PK_TransportDiagnostic.cancel_probe &&
        PK_TransportDiagnostic.cancel_probe(PK_TransportDiagnostic.cancel_user)) {
        PK_TransportDiagnostic.outcome |= 2u;
        PK_TransportRecord("cancelled", 0);
        return 1;
    }
    return 0;
}
static void PK_EndWaitCallback(void)
{
    PK_TransportDiagnostic.cancel_probe=NULL;
    PK_TransportDiagnostic.cancel_user=NULL;
}
static int PK_TransportCanSend(sPoKeysDevice *device)
{
    uint32_t i;
    if (PK_ReceiveState.poisoned) { PK_TransportRecord("stream_poisoned", 0); return 0; }
    if (PK_WaitCancelled()) return 0;
    if (PK_MotionReadyOverAge(PK_TransportMicroseconds())) {
        PK_TransportRecord("motion_before_send_deadline", 0); return 0;
    }
    for (i=0;i<PK_ReceiveState.retired_count;i++) if (PK_ReceiveState.retired_id[i] == device->requestID) {
        PK_PoisonEthernet(device); PK_TransportRecord("request_id_collision", 0); return 0;
    }
    return 1;
}
static void PK_TransportSent(sPoKeysDevice *device)
{
    PK_TransportDiagnostic.outcome |= 1u;
    PK_ReceiveState.active=1;
    PK_ReceiveState.active_id=device->requestID;
    PK_ReceiveState.active_command=device->request[1];
}
static void PK_AbandonEthernetResponse(sPoKeysDevice *device)
{
    if (!PK_ReceiveState.active || device->connectionParam != PK_ConnectionParam_TCP) return;
    if (PK_ReceiveState.retired_count >= 16) {
        PK_PoisonEthernet(device); PK_TransportRecord("retired_limit", 0);
    } else {
        uint32_t n=PK_ReceiveState.retired_count++;
        PK_ReceiveState.retired_id[n]=PK_ReceiveState.active_id;
        PK_ReceiveState.retired_command[n]=PK_ReceiveState.active_command;
    }
    PK_ReceiveState.active=0;
}

static int PK_ReadEthernetResponse(sPoKeysDevice *device)
{
    uint64_t started = PK_TransportMicroseconds();
    uint64_t ordinary_deadline = started + (uint64_t)device->socketTimeout * 1000u;
    uint64_t deadline = PK_TransportDiagnostic.motion_ready_deadline ?
        PK_TransportDiagnostic.motion_ready_deadline : ordinary_deadline;
    uint64_t now, remaining, wait_deadline;
    int result, idle=PK_IsIdleStatusTransfer(device), final_read;
    fd_set fds; struct timeval wait;
    PK_TransportDiagnostic.receive_started_us = started;
    for (;;) {
        now=PK_TransportMicroseconds();
        if (PK_WaitCancelled()) return -1;
        if (PK_IdleStatusOverAge(device,now)) { PK_TransportRecord("idle_age_limit",0); return -1; }
        if (PK_MotionReadyOverAge(now)) { PK_TransportRecord("motion_ready_age_limit",0); return -1; }
        if (now>=deadline) { PK_TransportRecord("select_timeout",0); return -1; }
        if (PK_ReceiveState.prefix_size==64) {
            memcpy(device->response,PK_ReceiveState.prefix,64);
            PK_TransportDiagnostic.bytes=64;
            goto complete_frame;
        }
        remaining=deadline-now;
        wait_deadline=PK_TransportDiagnostic.started_us+150000u;
        if (idle && wait_deadline-now<remaining) remaining=wait_deadline-now;
        /* One immutable transfer deadline; slices only bound Stop observation. */
        if ((PK_TransportDiagnostic.cancel_probe || device->request[1]==0xB0) && remaining>2000u)
            remaining=2000u;
        wait.tv_sec=(long)(remaining/1000000u); wait.tv_usec=(long)(remaining%1000000u);
        FD_ZERO(&fds); PK_TransportDiagnostic.select_calls++;
#ifdef WIN32
        FD_SET((SOCKET)device->devHandle,&fds);
        result = select(0, &fds, NULL, NULL, &wait);
#else
        FD_SET(*(int *)device->devHandle,&fds);
        result = select(*(int *)device->devHandle+1,&fds,NULL,NULL,&wait);
#endif
        PK_TransportDiagnostic.select_result = result;
        if (PK_WaitCancelled()) return -1;
        if (result==0 && PK_TransportMicroseconds()<deadline) continue;
        if (result<=0) {
            PK_TransportRecord(result==0?"select_timeout":"select_error",result<0?PK_TransportSocketError():0);
            return -1;
        }
        now=PK_TransportMicroseconds();
        if (PK_IdleStatusOverAge(device,now)) { PK_TransportRecord("idle_age_limit",0); return -1; }
        if (PK_MotionReadyOverAge(now)) { PK_TransportRecord("motion_ready_age_limit",0); return -1; }
        final_read=now>=deadline;
        if (final_read && !idle) { PK_TransportRecord("select_ready_late",0); return -1; }
        if (idle && final_read) PK_TransportDiagnostic.idle_final_read=1;
        if (PK_TransportDiagnostic.motion_ready_deadline && now>=ordinary_deadline)
            PK_TransportDiagnostic.motion_final_read=1;
        PK_TransportDiagnostic.recv_calls++;
#ifdef WIN32
        result=recv((SOCKET)device->devHandle,(char *)PK_ReceiveState.prefix+PK_ReceiveState.prefix_size,
            64-PK_ReceiveState.prefix_size,0);
#else
        result=recv(*(int *)device->devHandle,(char *)PK_ReceiveState.prefix+PK_ReceiveState.prefix_size,
            64-PK_ReceiveState.prefix_size,0);
#endif
        PK_TransportDiagnostic.recv_result = result;
        if (result<=0) {
            PK_TransportRecord(result==0?"recv_closed":"recv_error",result<0?PK_TransportSocketError():0);
            PK_PoisonEthernet(device); return -1;
        }
        PK_ReceiveState.prefix_size+=(uint32_t)result;
        memcpy(device->response,PK_ReceiveState.prefix,PK_ReceiveState.prefix_size);
        PK_TransportDiagnostic.bytes=(int)PK_ReceiveState.prefix_size;
        now=PK_TransportMicroseconds();
        if (PK_IdleStatusOverAge(device,now)) { PK_TransportRecord("idle_age_limit",0); return -1; }
        if (PK_MotionReadyOverAge(now)) { PK_TransportRecord("motion_ready_age_limit",0); return -1; }
        if (now>=deadline && (!idle || PK_ReceiveState.prefix_size!=64)) {
            PK_TransportRecord(idle?"idle_late_partial":"recv_late",0); return -1;
        }
        if (idle && now>=deadline) PK_TransportDiagnostic.idle_final_read=1;
        if (PK_TransportDiagnostic.motion_ready_deadline && now>=ordinary_deadline)
            PK_TransportDiagnostic.motion_final_read=1;
        if (device->connectionParam==PK_ConnectionParam_UDP) {
            PK_ReceiveState.prefix_size=0; PK_ReceiveState.active=0; return result;
        }
complete_frame:
        if (PK_ReceiveState.prefix_size==64) {
            uint32_t i;
            if (device->response[0]!=0xAA || device->response[7]!=getChecksum(device->response)) {
                PK_PoisonEthernet(device);
                PK_TransportRecord(device->response[0]!=0xAA?"header_id":"checksum",0); return -1;
            }
            /* The same command echo check is used by the official FastUSB
               reader. ID equality alone could accept a stale motion response
               whose damaged ID happens to match the following STOP request. */
            if (device->response[6]==device->requestID && device->response[1]==device->request[1]) {
                PK_ReceiveState.prefix_size=0; PK_ReceiveState.active=0;
                return 64;
            }
            for (i=0;i<PK_ReceiveState.retired_count;i++)
                if (device->response[6]==PK_ReceiveState.retired_id[i] &&
                    device->response[1]==PK_ReceiveState.retired_command[i]) break;
            if (i==PK_ReceiveState.retired_count) {
                PK_PoisonEthernet(device); PK_TransportRecord("unknown_response_id",0); return -1;
            }
            /* Drop only a proven abandoned response. No deadline reset and no
               decoding/crediting the abandoned motion's accepted count. */
            PK_ReceiveState.retired_count--;
            memmove(PK_ReceiveState.retired_id+i,PK_ReceiveState.retired_id+i+1,PK_ReceiveState.retired_count-i);
            memmove(PK_ReceiveState.retired_command+i,PK_ReceiveState.retired_command+i+1,PK_ReceiveState.retired_count-i);
            PK_ReceiveState.prefix_size=0; PK_TransportDiagnostic.stale_frames++;
        }
    }
}
static int PK_ReceiveEthernetResponse(sPoKeysDevice *device)
{
    int result=PK_ReadEthernetResponse(device);
    if (result!=64) PK_AbandonEthernetResponse(device);
    PK_EndWaitCallback();
    return result;
}

'''


def patch_transport_diagnostics(source: str) -> str:
    # Restrict instrumentation to the two response-bearing request functions.
    for name, end_marker in (('SendEthRequest', 'int32_t SendEthRequest_NoResponse'),
                             ('SendEthRequestBig', 'void PK_SetEthernetRetryCountAndTimeout')):
        start = source.index(f'int32_t {name}(sPoKeysDevice* device)')
        end = source.index(end_marker, start)
        block = source[start:end]
        block = replace_exact(block, '    while (1)', '    PK_TransportBegin(device);\n    while (1)', 1)
        block = replace_exact(block, 'debug_printf("\\nSending...");',
                              'if (!PK_TransportCanSend(device)) { PK_EndWaitCallback(); return PK_ERR_TRANSFER; }\n'
                              '        PK_TransportDiagnostic.send_calls++;\n        debug_printf("\\nSending...");', 1)
        # Assignment only records the existing syscall return; predicates stay identical.
        block, count = re.subn(r'if \((send(?:to)?\([^\n]+\)) (== -1|!= (?:64|512))\)',
                               r'if ((PK_TransportDiagnostic.send_result = result = \1) \2)', block)
        if count != 4: raise RuntimeError('Vendor send expressions changed; review diagnostic patch')
        for protocol in ('UDP', 'TCP'):
            marker = f'debug_printf("Error sending {protocol} report\\nAborting...\\n");'
            block = replace_exact(block, marker,
                'PK_TransportRecord("send", result < 0 ? PK_TransportSocketError() : 0);\n'
                '                PK_EndWaitCallback();\n'
                '                if (device->connectionParam == PK_ConnectionParam_TCP) PK_PoisonEthernet(device);\n                ' + marker, 1)
        block = replace_exact(block, '// Wait for the response',
                              'PK_TransportSent(device);\n        // Wait for the response', 1)
        for marker, stage in (('debug_printf(" Received!");', 'ok'),
                              ('debug_printf("!! Wrong checksum...");', 'checksum'),
                              ('debug_printf("!! Wrong response received!");', 'header_id')):
            block = replace_exact(block, marker, f'PK_TransportRecord("{stage}", 0);\n                        '+marker, 1)
        # A delayed validation cannot accept a status older than the total
        # idle age budget even when its receive completed inside that budget.
        block = replace_exact(block, 'PK_TransportRecord("ok", 0);',
            'if (PK_IdleStatusOverAge(device, PK_TransportMicroseconds())) {\n'
            '                            PK_TransportRecord("idle_age_limit", 0); return PK_ERR_TRANSFER;\n'
            '                        }\n'
            '                        if (PK_MotionReadyOverAge(PK_TransportMicroseconds())) {\n'
            '                            PK_TransportRecord("motion_ready_age_limit", 0); return PK_ERR_TRANSFER;\n'
            '                        }\n                        PK_TransportRecord("ok", 0);', 1)
        source = source[:start]+block+source[end:]
    return source


def patch_response_reader(source: str) -> str:
    # The ordinary and multipart readers differ only in upstream comments.
    # Check their complete identities before replacing either receive block.
    pattern = re.compile(r'#ifdef WIN32\n            FD_ZERO\(&fds\);[\s\S]*?'
        r'result = recv\(\*\(int\*\)device->devHandle, \(char \*\)device->response, 64, 0\);\n#endif')
    expected = [
        '444aea3f75b81a14b0d9a2df002066999b117f42b03aa2c947329e63520f1752',
        '52d08d3b7b38ece37c20916dbec2b5fb3ffa3743bde0c999adc5217078a77824',
    ]
    found = [hashlib.sha256(block.encode()).hexdigest() for block in pattern.findall(source)]
    if found != expected:
        raise RuntimeError('Vendor Ethernet response reader changed; review before patching')
    source = pattern.sub('            result = PK_ReceiveEthernetResponse(device);', source)
    # Winsock2 must precede windows.h; mstcpip exposes the optional OS-local
    # TCP_INFO query. The conditional capture reports unavailable on old SDKs.
    source = replace_exact(source, '#include "windows.h"',
        '#include <winsock2.h>\n    #include <ws2tcpip.h>\n    #include <mstcpip.h>\n    #include "windows.h"', 1)
    source = replace_exact(source, '    if (device == NULL) return NULL;',
        '    PK_ConnectionDiagnostic[0]=0;\n    if (device == NULL) return NULL;', 1)
    source = replace_exact(source, '    InitializeNewDevice(tmpDevice);',
        '    if (!PK_ConfigureEthernetSocket(tmpDevice)) {\n'
        '#ifdef WIN32\n        closesocket((SOCKET)tmpDevice->devHandle);\n'
        '#else\n        close(*(int *)tmpDevice->devHandle);\n        free(tmpDevice->devHandle);\n#endif\n'
        '        free(tmpDevice->devHandle2);\n        free(tmpDevice);\n        return NULL;\n    }\n'
        '    InitializeNewDevice(tmpDevice);', 1)
    # A malloc address/socket value can be reused by a later connection. Clear
    # stream state before its first request and when closing the old session.
    source = replace_exact(source, '    InitializeNewDevice(tmpDevice);',
        '    PK_ResetEthernetReceiveState(NULL);\n    InitializeNewDevice(tmpDevice);', 1)
    source = replace_exact(source, 'void PK_DisconnectNetworkDevice(sPoKeysDevice* device)\n{',
        'void PK_DisconnectNetworkDevice(sPoKeysDevice* device)\n{\n    PK_ResetEthernetReceiveState(device);', 1)
    source = replace_exact(source, 'sPoKeysDevice* PK_ConnectToNetworkDevice(sPoKeysNetworkDeviceSummary * device)',
        TCP_SOCKET_POLICY + '\nPOKEYSDECL void PK_ResetEthernetReceiveState(sPoKeysDevice *device);\n'
        'sPoKeysDevice* PK_ConnectToNetworkDevice(sPoKeysNetworkDeviceSummary * device)', 1)
    return replace_exact(source, 'int32_t SendEthRequest(sPoKeysDevice* device)',
                         TCP_RESPONSE_READER + 'int32_t SendEthRequest(sPoKeysDevice* device)', 1)


def patched_sources() -> list[Path]:
    BUILD.mkdir(parents=True, exist_ok=True)
    paths = []
    for original in sorted(VENDOR.glob("PoKeysLib*.c")):
        if original.name == "PoKeysLibCore.c":
            source = original.read_text(encoding="utf-8-sig")
            # Single USB send, bounded response wait, zero-init request IDs and
            # all device fields: upstream allocates these objects with malloc.
            source = replace_exact(source, "while (retries++ < 2)", "while (retries++ < 1)", 2)
            source = replace_exact(source, "hid_read(devHandle, device->response, 65)",
                                   "hid_read_timeout(devHandle, device->response, 65, 20)", 1)
            source = replace_exact(source, "while (waits++ < 50)", "while (waits++ < 1)", 1)
            source = source.replace("(sPoKeysDevice*)malloc(sizeof(sPoKeysDevice))",
                                    "(sPoKeysDevice*)calloc(1, sizeof(sPoKeysDevice))")
            target = BUILD / original.name
            target.write_text(source, encoding="utf-8")
            paths.append(target)
        elif original.name == "PoKeysLibCoreSockets.c":
            source = original.read_text(encoding="utf-8-sig")
            source = patch_response_reader(source)
            source = patch_transport_diagnostics(source)
            # Official retry loop sends twice at sendRetries=0. Correct the
            # boundary so a lost motion ACK never leads to a second send.
            source = replace_exact(source, "if (retries2++ > device->sendRetries) break;",
                                   "if (retries2++ >= device->sendRetries) break;", 3)
            # Official discovery takes no capacity argument. Bound its writes
            # to the 16 entries used by both upstream and our exported API.
            source = replace_exact(source, "nrOfDetectedBoards++;",
                                   "nrOfDetectedBoards++;\n                if (nrOfDetectedBoards >= 16) break;", 2)
            source = replace_exact(source, "(sPoKeysDevice*)malloc(sizeof(sPoKeysDevice))",
                                   "(sPoKeysDevice*)calloc(1, sizeof(sPoKeysDevice))", 1)
            target = BUILD / original.name
            target.write_text(source, encoding="utf-8")
            paths.append(target)
        else:
            paths.append(original)
    paths.append(VENDOR / "hid.c")
    return paths


def build(mock: bool = False) -> dict:
    sources = [ROOT / "tests/baseline/test_pokeys_native.c"] if mock else patched_sources()
    BUILD.mkdir(parents=True, exist_ok=True)
    BIN.mkdir(parents=True, exist_ok=True)
    vendor_name = "PoKeysMock" if mock else "PoKeysLib"
    wrapper_name = "ContourPoKeysMock" if mock else "ContourPoKeys"
    vswhere = Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")) / "Microsoft Visual Studio/Installer/vswhere.exe"
    install = subprocess.check_output([str(vswhere), "-products", "*", "-requires",
        "Microsoft.VisualStudio.Component.VC.Tools.x86.x64", "-latest", "-property", "installationPath"], text=True).strip()
    if not install:
        raise RuntimeError("MSVC C++ build tools not found")
    vcvars = Path(install) / "VC/Auxiliary/Build/vcvars64.bat"
    official_rsp = BUILD / f"{vendor_name}.rsp"
    official_rsp.write_text(" ".join([
        "/nologo /LD /O2 /MD /std:c11 /DWIN32 /D_CRT_SECURE_NO_WARNINGS /DPOKEYSDLL /DPOKEYSDLLEXPORT",
        f'/I"{VENDOR}"', *[f'"{p}"' for p in sources],
        "/link /NOLOGO setupapi.lib ws2_32.lib iphlpapi.lib",
        f'/OUT:"{BIN / (vendor_name + ".dll")}"', f'/IMPLIB:"{BUILD / (vendor_name + ".lib")}"'
    ]), encoding="utf-8")
    wrapper_rsp = BUILD / f"{wrapper_name}.rsp"
    wrapper_rsp.write_text(" ".join([
        "/nologo /LD /O2 /MD /W4 /std:c11 /DWIN32 /D_CRT_SECURE_NO_WARNINGS",
        "/DPKC_TRANSPORT_DIAGNOSTICS",
        f'/I"{VENDOR}"', f'"{ROOT / "native/pokeys_bridge.c"}"',
        f'"{BUILD / (vendor_name + ".lib")}"', "/link /NOLOGO",
        f'/OUT:"{BIN / (wrapper_name + ".dll")}"', f'/IMPLIB:"{BUILD / (wrapper_name + ".lib")}"'
    ]), encoding="utf-8")
    # Compile the same generated transport into the localhost fixture. Only
    # this test copy has delay callbacks, allowing deterministic scheduling
    # overruns without exposing a hook or changing clocks in the real DLL.
    transport_sources = []
    if not mock:
        for source_path in sources:
            if source_path.name == "PoKeysLibCoreSockets.c":
                source = source_path.read_text(encoding="utf-8")
                source = replace_exact(source, 'static int PK_ConfigureEthernetSocket(sPoKeysDevice *device)',
                    'int PK_TransportTestSetSockOpt(SOCKET,int,int,const char *,int);\n'
                    'int PK_TransportTestGetSockOpt(SOCKET,int,int,char *,int *);\n'
                    'void PK_TransportTestInitialize(sPoKeysDevice *);\n'
                    'static int PK_ConfigureEthernetSocket(sPoKeysDevice *device)', 1)
                source = replace_exact(source, 'result=setsockopt((SOCKET)',
                    'result=PK_TransportTestSetSockOpt((SOCKET)', 1)
                source = replace_exact(source, 'result=getsockopt((SOCKET)',
                    'result=PK_TransportTestGetSockOpt((SOCKET)', 1)
                source = replace_exact(source, '    InitializeNewDevice(tmpDevice);',
                    '    PK_TransportTestInitialize(tmpDevice);', 1)
                source = replace_exact(source, 'static void PK_CaptureTcpFailure(sPKTransportDiagnostic *d)',
                    'int PK_TransportTestIoctl(SOCKET,DWORD,void *,DWORD,void *,DWORD,DWORD *,LPWSAOVERLAPPED,LPWSAOVERLAPPED_COMPLETION_ROUTINE);\n'
                    'static void PK_CaptureTcpFailure(sPKTransportDiagnostic *d)', 1)
                source = replace_exact(source, 'result=WSAIoctl((SOCKET)',
                    'result=PK_TransportTestIoctl((SOCKET)', 1)
                source = replace_exact(source, 'static void PK_TransportBegin(sPoKeysDevice *device)',
                    'void PK_TransportTestDelay(int phase);\n'
                    'int PK_TransportTestSend(SOCKET,const char *,int,int);\n'
                    'static void PK_TransportBegin(sPoKeysDevice *device)', 1)
                source = replace_exact(source, 'result = send((SOCKET)',
                    'result = PK_TransportTestSend((SOCKET)', 2)
                source = replace_exact(source, 'static int PK_ReadEthernetResponse(sPoKeysDevice *device)',
                    'int PK_TransportTestSelect(int,fd_set *,fd_set *,fd_set *,const struct timeval *);\n'
                    'static int PK_ReadEthernetResponse(sPoKeysDevice *device)', 1)
                source = replace_exact(source, 'result = select(0, &fds, NULL, NULL, &wait);',
                    'result = PK_TransportTestSelect(0, &fds, NULL, NULL, &wait);', 1)
                for marker, phase in (('PK_TransportDiagnostic.started_us = PK_TransportMicroseconds();', 0),
                                      ('PK_TransportDiagnostic.select_result = result;', 1),
                                      ('PK_TransportDiagnostic.recv_result = result;', 2)):
                    source = replace_exact(source, marker, marker+f'\n    PK_TransportTestDelay({phase});', 1)
                source_path = BUILD / "PoKeysLibCoreSockets_transport_test.c"
                source_path.write_text(source, encoding="utf-8")
            transport_sources.append(source_path)
    transport_rsp = BUILD / "transport_test.rsp"
    transport_rsp.write_text(" ".join([
        "/nologo /O2 /MD /std:c11 /DWIN32 /D_CRT_SECURE_NO_WARNINGS /DPOKEYSDLL /DPOKEYSDLLEXPORT",
        f'/I"{VENDOR}"', f'"{ROOT / "tests/baseline/test_pokeys_transport.c"}"',
        *[f'"{p}"' for p in transport_sources], "/link /NOLOGO setupapi.lib ws2_32.lib iphlpapi.lib",
        f'/OUT:"{BIN / "pokeys-transport-test.exe"}"'
    ]), encoding="utf-8")
    command = BUILD / ("build_mock.cmd" if mock else "build.cmd")
    command.write_text(f'@echo off\nset "PATH={vswhere.parent};%PATH%"\ncall "{vcvars}" >nul\nif errorlevel 1 exit /b 1\n'
                       f'cl @"{official_rsp}"\nif errorlevel 1 exit /b 1\n'
                       f'cl @"{wrapper_rsp}"\nif errorlevel 1 exit /b 1\n' +
                       (f'cl @"{transport_rsp}"\n' if not mock else '') +
                       'exit /b %errorlevel%\n', encoding="utf-8")
    result = subprocess.run(["cmd.exe", "/d", "/c", str(command)], cwd=BUILD,
                            capture_output=True, text=True)
    log = BUILD / ("build_mock.log" if mock else "build.log")
    log.write_text(result.stdout + result.stderr, encoding="utf-8")
    if result.returncode:
        print(result.stdout + result.stderr)
        raise RuntimeError(f"PoKeys build failed; see {log}")
    metadata = {
        "vendor_commit": "b4945fdaa5fbbc69f141219465257dc6b99320a2",
        "platform": "Windows x64", "transport_retries": 0,
        "dlls": [str(BIN / (vendor_name + ".dll")), str(BIN / (wrapper_name + ".dll"))],
        "hardware_accessed": False,
        "mock_transport": mock,
    }
    (BUILD / ("build_mock.json" if mock else "build.json")).write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    return metadata


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--mock", action="store_true", help="Build only the isolated mock transport DLLs")
    print(json.dumps(build(mock=parser.parse_args().mock), indent=2))
