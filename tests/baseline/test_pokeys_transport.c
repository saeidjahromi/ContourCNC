/* Real compiled vendor transport, exclusively against 127.0.0.1. Peers model
   missing, fragmented, delayed and corrupt replies. No discovery/device I/O. */
#include <winsock2.h>
#include <windows.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define POKEYSDLL
#include "PoKeysLib.h"
POKEYSDECL int32_t PK_GetEthernetDiagnostic(sPoKeysDevice *,char *,uint32_t);
POKEYSDECL int32_t PK_GetEthernetConnectionDiagnostic(char *,uint32_t);
POKEYSDECL void PK_SetEthernetMotionReadyDeadline(sPoKeysDevice *,uint64_t);
POKEYSDECL void PK_SetEthernetMotionWait(sPoKeysDevice *,uint64_t,int32_t (*)(void *),void *);
POKEYSDECL uint32_t PK_GetEthernetWaitOutcome(sPoKeysDevice *);
POKEYSDECL void PK_ResetEthernetReceiveState(sPoKeysDevice *);

typedef struct {
    SOCKET peer;
    int request_size, split, initial_delay_us, fragment_delay_us;
    int corrupt, close_early, drip, total, server_error;
} reply_peer;

static uint64_t now_us(void) {
    LARGE_INTEGER counter,frequency;
    QueryPerformanceCounter(&counter); QueryPerformanceFrequency(&frequency);
    return (uint64_t)(counter.QuadPart/frequency.QuadPart)*1000000+
        (uint64_t)(counter.QuadPart%frequency.QuadPart)*1000000/(uint64_t)frequency.QuadPart;
}
static void delay_us(int delay) {
    uint64_t until=now_us()+(uint64_t)delay;
    while(now_us()<until) SwitchToThread();
}
static int injected_delay_us[3];
static int motion_ready_budget_us;
static int select_zero_limit,select_zero_delay_us,select_zero_final_delay_us;
static int select_zero_returns,select_wait_count,select_waits_us[16];
static int injected_send_limit,test_send_calls;
static int socket_policy_mode,socket_policy_step,socket_policy_order,initialize_calls,initialize_verified;
static int tcp_info_calls,tcp_info_fail;
static uint8_t request_id_start;
/* Linked only into this executable's generated transport copy. Production
   PoKeysLib.dll has neither these calls nor a configurable delay hook. */
void PK_TransportTestDelay(int phase) {
    int delay=injected_delay_us[phase];
    injected_delay_us[phase]=0;
    if(delay) delay_us(delay);
}
int PK_TransportTestSend(SOCKET socket,const char *data,int size,int flags) {
    int limit=injected_send_limit;
    injected_send_limit=0; test_send_calls++;
    return send(socket,data,limit && limit<size?limit:size,flags);
}
int PK_TransportTestSetSockOpt(SOCKET socket,int level,int option,const char *value,int size) {
    socket_policy_order=socket_policy_order && ++socket_policy_step==1;
    if(socket_policy_mode==1) { WSASetLastError(WSAEINVAL); return SOCKET_ERROR; }
    return setsockopt(socket,level,option,value,size);
}
int PK_TransportTestGetSockOpt(SOCKET socket,int level,int option,char *value,int *size) {
    socket_policy_order=socket_policy_order && ++socket_policy_step==2;
    if(socket_policy_mode==2) { WSASetLastError(WSAEINVAL); return SOCKET_ERROR; }
    if(socket_policy_mode==3) { *(int *)value=0; *size=sizeof(int); return 0; }
    return getsockopt(socket,level,option,value,size);
}
void PK_TransportTestInitialize(sPoKeysDevice *device) {
    int value=0,size=sizeof(value);
    initialize_calls++;
    socket_policy_order=socket_policy_order && ++socket_policy_step==3;
    initialize_verified=getsockopt((SOCKET)device->devHandle,IPPROTO_TCP,TCP_NODELAY,
        (char *)&value,&size)==0 && value==1;
    /* The constructor's real initialization would query a controller. The
       localhost policy test substitutes only this point, after option checks. */
}
int PK_TransportTestIoctl(SOCKET socket,DWORD code,void *input,DWORD input_size,
    void *output,DWORD output_size,DWORD *bytes,LPWSAOVERLAPPED overlapped,
    LPWSAOVERLAPPED_COMPLETION_ROUTINE complete) {
    tcp_info_calls++;
    if(tcp_info_fail) { WSASetLastError(WSAEOPNOTSUPP); return SOCKET_ERROR; }
    return WSAIoctl(socket,code,input,input_size,output,output_size,bytes,overlapped,complete);
}
int PK_TransportTestSelect(int nfds,fd_set *readfds,fd_set *writefds,fd_set *exceptfds,
                           const struct timeval *timeout) {
    if(select_wait_count<16)
        select_waits_us[select_wait_count]=(int)(timeout->tv_sec*1000000+timeout->tv_usec);
    select_wait_count++;
    if(select_zero_returns<select_zero_limit) {
        select_zero_returns++;
        delay_us(select_zero_returns==select_zero_limit && select_zero_final_delay_us?
            select_zero_final_delay_us:select_zero_delay_us);
        return 0;
    }
    return select(nfds,readfds,writefds,exceptfds,timeout);
}
static DWORD WINAPI reply_thread(void *argument) {
    reply_peer *p=(reply_peer *)argument;
    unsigned char request[512],reply[64]={0};
    char remaining[2048]; int n,i,offset;
    while(p->total<p->request_size) {
        n=recv(p->peer,(char *)request+p->total,p->request_size-p->total,0);
        if(n<=0) { p->server_error=1; return 0; }
        p->total+=n;
    }
    offset=p->request_size-64;
    reply[0]=0xAA; reply[1]=request[offset+1]; reply[2]=1;
    reply[6]=(uint8_t)(request[offset+6]+(p->corrupt==1));
    for(i=0;i<7;i++) reply[7]=(uint8_t)(reply[7]+reply[i]);
    if(p->corrupt==2) reply[7]^=1;
    reply[8]=3; reply[9]=1; reply[63]=(uint8_t)(request[3]+0x5A);
    if(p->corrupt==3) reply[63]^=1;
    delay_us(p->initial_delay_us);
    if(p->drip) {
        for(i=0;i<64;i+=8) {
            if(send(p->peer,(char *)reply+i,8,0)!=8) { p->server_error=2; break; }
            if(i<56) delay_us(p->fragment_delay_us);
        }
    } else if(p->split) {
        if(send(p->peer,(char *)reply,p->split,0)!=p->split) p->server_error=2;
        if(p->close_early) shutdown(p->peer,SD_SEND);
        else {
            delay_us(p->fragment_delay_us);
            if(send(p->peer,(char *)reply+p->split,64-p->split,0)!=64-p->split) p->server_error=2;
        }
    } else if(send(p->peer,(char *)reply,64,0)!=64) p->server_error=2;
    while((n=recv(p->peer,remaining,sizeof(remaining),0))>0) p->total+=n;
    return 0;
}

static int reply_case(const char *name,int large,int split,int initial_us,int fragment_us,
                      int corrupt,int close_early,int drip,int expected,
                      int timeout_ms,int before_send_us,int after_select_us,int after_recv_us) {
    SOCKET listener=INVALID_SOCKET,client=INVALID_SOCKET,peer=INVALID_SOCKET;
    struct sockaddr_in address;
    int address_size=sizeof(address),one=1,result,good,i;
    uint8_t multipart[512]; sPoKeysDevice device;
    char diagnostic[384]="";
    reply_peer reply; HANDLE thread; uint64_t start,elapsed;
    memset(&address,0,sizeof(address)); memset(&device,0,sizeof(device)); memset(&reply,0,sizeof(reply));
    PK_ResetEthernetReceiveState(NULL);
    address.sin_family=AF_INET; address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    listener=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(listener==INVALID_SOCKET || bind(listener,(const struct sockaddr *)&address,sizeof(address)) ||
       listen(listener,1) || getsockname(listener,(struct sockaddr *)&address,&address_size)) return 0;
    client=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(client==INVALID_SOCKET || connect(client,(const struct sockaddr *)&address,sizeof(address))) return 0;
    peer=accept(listener,NULL,NULL); closesocket(listener);
    if(peer==INVALID_SOCKET) return 0;
    /* The fixture deliberately exposes fragments rather than letting the peer's
       Nagle coalescing conceal the transport bug. Production socket unchanged. */
    setsockopt(peer,IPPROTO_TCP,TCP_NODELAY,(const char *)&one,sizeof(one));
    reply.peer=peer; reply.request_size=large?512:64; reply.split=split;
    reply.initial_delay_us=initial_us; reply.fragment_delay_us=fragment_us;
    reply.corrupt=corrupt; reply.close_early=close_early; reply.drip=drip;
    device.devHandle=(void *)client; device.connectionType=PK_DeviceType_NetworkDevice;
    device.connectionParam=PK_ConnectionParam_TCP; device.socketTimeout=(uint32_t)timeout_ms;
    device.sendRetries=0; device.readRetries=0; device.multiPartBuffer=multipart;
    device.PEv2.PulseEngineEnabled=3; device.PEv2.newMotionBufferEntries=1;
    select_zero_returns=select_wait_count=0;
    memset(select_waits_us,0,sizeof(select_waits_us));
    thread=CreateThread(NULL,0,reply_thread,&reply,0,NULL);
    if(!thread) return 0;
    injected_delay_us[0]=before_send_us;
    injected_delay_us[1]=after_select_us;
    injected_delay_us[2]=after_recv_us;
    start=now_us();
    PK_SetEthernetMotionReadyDeadline(&device,motion_ready_budget_us?start+motion_ready_budget_us:0);
    result=large?PK_PEv2_BufferFillLarge_16(&device):PK_PEv2_StatusGet(&device);
    elapsed=now_us()-start;
    PK_GetEthernetDiagnostic(&device,diagnostic,sizeof(diagnostic));
    shutdown(client,SD_SEND);
    if(WaitForSingleObject(thread,2000)!=WAIT_OBJECT_0) return 0;
    CloseHandle(thread); closesocket(client); closesocket(peer);
    good=result==expected && reply.total==reply.request_size && !reply.server_error;
    printf("{\"name\":\"%s\",\"result\":%d,\"expected\":%d,\"request_bytes\":%d,\"elapsed_us\":%llu,\"passed\":%s,\"diagnostic\":\"%s\",\"select_zero_returns\":%d,\"select_waits_us\":[",
        name,result,expected,reply.total,(unsigned long long)elapsed,good?"true":"false",diagnostic,select_zero_returns);
    for(i=0;i<select_wait_count && i<16;i++) printf("%s%d",i?",":"",select_waits_us[i]);
    printf("]}");
    return good;
}

static int early_select_case(const char *name,int large,int deadline) {
    int result;
    /* First two timeouts return early even with a reply already queued. The
       final timeout in the deadline case overruns the ORIGINAL 20 ms budget.
       Record every requested wait so renewal is detected independently of
       scheduler jitter. This hook exists only in the localhost executable. */
    select_zero_limit=deadline?3:2;
    select_zero_delay_us=1000;
    select_zero_final_delay_us=deadline?25000:0;
    result=reply_case(name,large,large && !deadline?32:0,0,3000,0,0,0,
        deadline && !motion_ready_budget_us?PK_ERR_TRANSFER:PK_OK,20,0,0,0);
    select_zero_limit=select_zero_delay_us=select_zero_final_delay_us=0;
    return result;
}

static int exercise(int large) {
    SOCKET listener=INVALID_SOCKET, client=INVALID_SOCKET, peer=INVALID_SOCKET;
    struct sockaddr_in address;
    int address_size=sizeof(address), total=0, n, result;
    char bytes[2048];
    uint8_t multipart[512];
    sPoKeysDevice device;
    memset(&address,0,sizeof(address)); memset(&device,0,sizeof(device));
    address.sin_family=AF_INET; address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    listener=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(listener==INVALID_SOCKET || bind(listener,(const struct sockaddr *)&address,sizeof(address)) ||
       listen(listener,1) || getsockname(listener,(struct sockaddr *)&address,&address_size)) return -1;
    client=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(client==INVALID_SOCKET || connect(client,(const struct sockaddr *)&address,sizeof(address))) return -2;
    peer=accept(listener,NULL,NULL); closesocket(listener);
    if(peer==INVALID_SOCKET) return -3;
    device.devHandle=(void *)client; device.connectionType=PK_DeviceType_NetworkDevice;
    device.connectionParam=PK_ConnectionParam_TCP; device.socketTimeout=20;
    device.sendRetries=0; device.readRetries=0; device.multiPartBuffer=multipart;
    device.PEv2.PulseEngineEnabled=3; device.PEv2.newMotionBufferEntries=1;
    result=large?PK_PEv2_BufferFillLarge_16(&device):PK_PEv2_BufferFill_16(&device);
    shutdown(client,SD_SEND);
    while((n=recv(peer,bytes,sizeof(bytes),0))>0) total+=n;
    closesocket(client); closesocket(peer);
    if(result!=PK_ERR_TRANSFER) return -4;
    return total;
}

typedef struct { SOCKET socket; int prefix, corrupt, bytes, error; } stop_peer;
static void make_reply(unsigned char *reply,const unsigned char *request) {
    int i; memset(reply,0,64); reply[0]=0xAA; reply[1]=request[1]; reply[6]=request[6];
    for(i=0;i<7;i++) reply[7]=(uint8_t)(reply[7]+reply[i]);
}
static int receive_exact(SOCKET socket,unsigned char *p,int size) {
    int total=0,n;
    while(total<size) { n=recv(socket,(char *)p+total,size-total,0); if(n<=0) return total; total+=n; }
    return total;
}
static DWORD WINAPI stop_peer_thread(void *arg) {
    stop_peer *p=(stop_peer *)arg; unsigned char request[512],motion[64],stop[64],reply[64],extra[128];
    int n;
    p->bytes=receive_exact(p->socket,request,512);
    if(p->bytes!=512) { p->error=1; return 0; }
    make_reply(motion,request+448);
    if(p->corrupt) { motion[6]++; motion[7]++; }
    if(p->prefix && send(p->socket,(char *)motion,p->prefix,0)!=p->prefix) { p->error=2; return 0; }
    n=receive_exact(p->socket,stop,64); p->bytes+=n;
    if(n!=64 || stop[1]!=0x85 || stop[2]!=2 || stop[3]!=0) { p->error=3; return 0; }
    make_reply(reply,stop);
    memcpy(extra,motion+p->prefix,64-p->prefix);
    memcpy(extra+64-p->prefix,reply,64);
    if(send(p->socket,(char *)extra,128-p->prefix,0)!=128-p->prefix) { p->error=4; return 0; }
    while((n=recv(p->socket,(char *)extra,sizeof(extra),0))>0) p->bytes+=n;
    return 0;
}
static int32_t cancel_after(void *user) { return now_us()>=*(uint64_t *)user; }
static int cancel_stop_case(const char *name,int prefix,int corrupt,int cancel) {
    SOCKET listener,client,peer; struct sockaddr_in address={0};
    int size=sizeof(address),one=1,motion,stopped,good; uint64_t start,cancel_at,elapsed;
    sPoKeysDevice device={0}; uint8_t multipart[512]; stop_peer fixture={0}; HANDLE thread;
    char diagnostic[768]="",stop_diagnostic[768]=""; uint32_t outcome;
    PK_ResetEthernetReceiveState(NULL);
    address.sin_family=AF_INET; address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    listener=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(listener==INVALID_SOCKET || bind(listener,(const struct sockaddr *)&address,sizeof(address)) ||
       listen(listener,1) || getsockname(listener,(struct sockaddr *)&address,&size)) return 0;
    client=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(client==INVALID_SOCKET || connect(client,(const struct sockaddr *)&address,sizeof(address))) return 0;
    peer=accept(listener,NULL,NULL); closesocket(listener); if(peer==INVALID_SOCKET) return 0;
    setsockopt(peer,IPPROTO_TCP,TCP_NODELAY,(const char *)&one,sizeof(one));
    fixture.socket=peer; fixture.prefix=prefix; fixture.corrupt=corrupt;
    device.devHandle=(void *)client; device.connectionType=PK_DeviceType_NetworkDevice;
    device.connectionParam=PK_ConnectionParam_TCP; device.socketTimeout=20; device.multiPartBuffer=multipart;
    device.PEv2.PulseEngineEnabled=8; device.PEv2.newMotionBufferEntries=28;
    thread=CreateThread(NULL,0,stop_peer_thread,&fixture,0,NULL); if(!thread) return 0;
    device.requestID=request_id_start;
    select_wait_count=0; start=now_us(); cancel_at=start+8000;
    injected_delay_us[2]=prefix==64?30000:0;
    PK_SetEthernetMotionWait(&device,cancel?start+60000:0,cancel?cancel_after:NULL,&cancel_at);
    motion=PK_PEv2_BufferFillLarge_16(&device); elapsed=now_us()-start;
    outcome=PK_GetEthernetWaitOutcome(&device);
    PK_GetEthernetDiagnostic(&device,diagnostic,sizeof(diagnostic));
    device.PEv2.PulseEngineStateSetup=PK_PEState_peSTOPPED;
    stopped=PK_PEv2_PulseEngineStateSet(&device);
    PK_GetEthernetDiagnostic(&device,stop_diagnostic,sizeof(stop_diagnostic));
    shutdown(client,SD_BOTH);
    if(WaitForSingleObject(thread,2000)!=WAIT_OBJECT_0) return 0;
    CloseHandle(thread); closesocket(client); closesocket(peer);
    good=motion==PK_ERR_TRANSFER && outcome==(cancel?3u:1u) && stopped==(corrupt?PK_ERR_TRANSFER:PK_OK) &&
        fixture.bytes==576 && !fixture.error && select_wait_count>1 && select_waits_us[0]<=2000 &&
        (corrupt || strstr(stop_diagnostic,"stale=1"));
    printf("{\"name\":\"%s\",\"passed\":%s,\"motion\":%d,\"stop\":%d,\"bytes\":%d,\"cancel_us\":%llu,\"diagnostic\":\"%s\",\"stop_diagnostic\":\"%s\"}",
        name,good?"true":"false",motion,stopped,fixture.bytes,(unsigned long long)elapsed,diagnostic,stop_diagnostic);
    return good;
}
static int send_guard_case(const char *name,int short_size) {
    SOCKET listener,client,peer; struct sockaddr_in address={0};
    int size=sizeof(address),result,stopped=0,total=0,n,good;
    sPoKeysDevice device={0}; uint8_t multipart[512]; char bytes[512],diagnostic[512]="";
    uint64_t cancel_at=0; uint32_t outcome;
    PK_ResetEthernetReceiveState(NULL);
    address.sin_family=AF_INET; address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    listener=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(listener==INVALID_SOCKET || bind(listener,(const struct sockaddr *)&address,sizeof(address)) ||
       listen(listener,1) || getsockname(listener,(struct sockaddr *)&address,&size)) return 0;
    client=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(client==INVALID_SOCKET || connect(client,(const struct sockaddr *)&address,sizeof(address))) return 0;
    peer=accept(listener,NULL,NULL); closesocket(listener); if(peer==INVALID_SOCKET) return 0;
    device.devHandle=(void *)client; device.connectionType=PK_DeviceType_NetworkDevice;
    device.connectionParam=PK_ConnectionParam_TCP; device.socketTimeout=20; device.multiPartBuffer=multipart;
    device.PEv2.PulseEngineEnabled=8; device.PEv2.newMotionBufferEntries=28;
    injected_send_limit=short_size; test_send_calls=0;
    PK_SetEthernetMotionWait(&device,0,short_size?NULL:cancel_after,&cancel_at);
    result=PK_PEv2_BufferFillLarge_16(&device);
    outcome=PK_GetEthernetWaitOutcome(&device);
    if(short_size) {
        device.PEv2.PulseEngineStateSetup=PK_PEState_peSTOPPED;
        stopped=PK_PEv2_PulseEngineStateSet(&device);
    }
    PK_GetEthernetDiagnostic(&device,diagnostic,sizeof(diagnostic));
    shutdown(client,SD_SEND);
    while((n=recv(peer,bytes,sizeof(bytes),0))>0) total+=n;
    closesocket(client); closesocket(peer);
    good=result==PK_ERR_TRANSFER && outcome==(short_size?4u:2u) && total==short_size &&
        test_send_calls==(short_size?1:0) && (!short_size ||
        (stopped==PK_ERR_TRANSFER && strstr(diagnostic,"stage=stream_poisoned")));
    printf("{\"name\":\"%s\",\"passed\":%s,\"bytes\":%d,\"send_calls\":%d,\"outcome\":%u,\"diagnostic\":\"%s\"}",
        name,good?"true":"false",total,test_send_calls,outcome,diagnostic);
    return good;
}
static int send_error_case(char *diagnostic,uint32_t capacity) {
    sPoKeysDevice device; int result;
    memset(&device,0,sizeof(device));
    /* An invalid handle exercises Winsock's error path without a network send. */
    device.devHandle=(void *)INVALID_SOCKET;
    device.connectionType=PK_DeviceType_NetworkDevice;
    device.connectionParam=PK_ConnectionParam_TCP; device.socketTimeout=20;
    result=PK_PEv2_StatusGet(&device);
    PK_GetEthernetDiagnostic(&device,diagnostic,capacity);
    return result==PK_ERR_TRANSFER && strstr(diagnostic,"stage=send ") && strstr(diagnostic,"wsa=10038 ");
}
static int open_pair(SOCKET *client,SOCKET *peer) {
    SOCKET listener; struct sockaddr_in address={0}; int size=sizeof(address);
    address.sin_family=AF_INET; address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    listener=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(listener==INVALID_SOCKET || bind(listener,(const struct sockaddr *)&address,sizeof(address)) ||
       listen(listener,1) || getsockname(listener,(struct sockaddr *)&address,&size)) return 0;
    *client=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(*client==INVALID_SOCKET || connect(*client,(const struct sockaddr *)&address,sizeof(address))) return 0;
    *peer=accept(listener,NULL,NULL); closesocket(listener);
    return *peer!=INVALID_SOCKET;
}
static int socket_policy_case(const char *name,int mode) {
    SOCKET listener,peer; struct sockaddr_in address={0};
    sPoKeysNetworkDeviceSummary endpoint={0}; sPoKeysDevice *device;
    int total=0,n,good; char bytes[64],diagnostic[192]="";
    const char *reason[]={"","setsockopt error=10022","getsockopt error=10022","expected=1 actual=0"};
    address.sin_family=AF_INET; address.sin_addr.s_addr=htonl(INADDR_LOOPBACK); address.sin_port=htons(20055);
    listener=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    if(listener==INVALID_SOCKET || bind(listener,(const struct sockaddr *)&address,sizeof(address)) ||
       listen(listener,1)) return 0;
    endpoint.IPaddress[0]=127; endpoint.IPaddress[3]=1;
    socket_policy_mode=mode; socket_policy_step=0; socket_policy_order=1;
    initialize_calls=initialize_verified=0;
    device=PK_ConnectToNetworkDevice(&endpoint);
    peer=accept(listener,NULL,NULL); closesocket(listener);
    if(peer==INVALID_SOCKET) return 0;
    PK_GetEthernetConnectionDiagnostic(diagnostic,sizeof(diagnostic));
    good=socket_policy_order && (mode?
        (!device && !initialize_calls && strstr(diagnostic,reason[mode])):
        (device && initialize_calls==1 && initialize_verified && !diagnostic[0]));
    if(device) PK_DisconnectDevice(device);
    while((n=recv(peer,bytes,sizeof(bytes),0))>0) total+=n;
    closesocket(peer); good=good && total==0;
    printf("{\"name\":\"%s\",\"passed\":%s,\"init_calls\":%d,\"init_verified\":%d,\"request_bytes\":%d,\"diagnostic\":\"%s\"}",
        name,good?"true":"false",initialize_calls,initialize_verified,total,diagnostic);
    socket_policy_mode=0;
    return good;
}
typedef struct { SOCKET socket; int total,error; } rollover_peer;
static DWORD WINAPI rollover_peer_thread(void *argument) {
    rollover_peer *p=(rollover_peer *)argument;
    unsigned char request[512],reply[64],extra[64]; int batch,i,n;
    for(batch=0;batch<2;batch++) {
        n=receive_exact(p->socket,request,512); p->total+=n;
        if(n!=512) { p->error=1; return 0; }
        for(i=0;i<8;i++) {
            unsigned char *packet=request+64*i;
            int flags=i|(i==0?8:i==7?16:0),sum=0,j;
            for(j=0;j<7;j++) sum+=packet[j];
            if(packet[0]!=0xBB || packet[1]!=0xB0 || packet[2]!=flags ||
               packet[6]!=(uint8_t)(248+batch*8+i) || packet[7]!=(uint8_t)sum) p->error=2;
        }
        make_reply(reply,request+448); reply[2]=28; reply[7]=(uint8_t)(reply[7]+28);
        reply[8]=8; reply[9]=1;
        if(send(p->socket,(char *)reply,64,0)!=64) { p->error=3; return 0; }
    }
    while((n=recv(p->socket,(char *)extra,sizeof(extra),0))>0) p->total+=n;
    return 0;
}
static int rollover_case(void) {
    SOCKET client,peer; sPoKeysDevice device={0}; uint8_t multipart[512];
    rollover_peer fixture={0}; HANDLE thread; int first,second,first_id,good;
    PK_ResetEthernetReceiveState(NULL);
    if(!open_pair(&client,&peer)) return 0;
    device.devHandle=(void *)client; device.connectionType=PK_DeviceType_NetworkDevice;
    device.connectionParam=PK_ConnectionParam_TCP; device.socketTimeout=20; device.multiPartBuffer=multipart;
    device.PEv2.PulseEngineEnabled=8; device.PEv2.newMotionBufferEntries=28; device.requestID=247;
    fixture.socket=peer; thread=CreateThread(NULL,0,rollover_peer_thread,&fixture,0,NULL); if(!thread) return 0;
    tcp_info_calls=0;
    first=PK_PEv2_BufferFillLarge_16(&device); first_id=device.requestID;
    second=PK_PEv2_BufferFillLarge_16(&device);
    shutdown(client,SD_SEND);
    if(WaitForSingleObject(thread,2000)!=WAIT_OBJECT_0) return 0;
    CloseHandle(thread); closesocket(client); closesocket(peer);
    good=first==PK_OK && second==PK_OK && first_id==255 && device.requestID==7 &&
        fixture.total==1024 && !fixture.error && tcp_info_calls==0;
    printf("{\"name\":\"multipart_ids_255_then_7\",\"passed\":%s,\"first_id\":%d,\"second_id\":%u,\"request_bytes\":%d,\"tcp_info_calls\":%d}",
        good?"true":"false",first_id,device.requestID,fixture.total,tcp_info_calls);
    return good;
}
static int tcp_info_case(int unavailable) {
    SOCKET client,peer; sPoKeysDevice device={0}; uint8_t multipart[512];
    char diagnostic[768]="",again[768]="",bytes[512]; int result,total=0,n,good;
    PK_ResetEthernetReceiveState(NULL);
    if(!open_pair(&client,&peer)) return 0;
    device.devHandle=(void *)client; device.connectionType=PK_DeviceType_NetworkDevice;
    device.connectionParam=PK_ConnectionParam_TCP; device.socketTimeout=20; device.multiPartBuffer=multipart;
    device.PEv2.PulseEngineEnabled=8; device.PEv2.newMotionBufferEntries=28;
    tcp_info_calls=0; tcp_info_fail=unavailable;
    result=PK_PEv2_BufferFillLarge_16(&device);
    PK_GetEthernetDiagnostic(&device,diagnostic,sizeof(diagnostic));
    PK_GetEthernetDiagnostic(&device,again,sizeof(again));
    shutdown(client,SD_SEND);
    while((n=recv(peer,bytes,sizeof(bytes),0))>0) total+=n;
    closesocket(client); closesocket(peer); tcp_info_fail=0;
    good=result==PK_ERR_TRANSFER && total==512 && tcp_info_calls==1 && !strcmp(diagnostic,again) &&
        strstr(diagnostic,unavailable?"tcp_info=unavailable(os) info_error=10045":"tcp_info=ok");
    printf("{\"name\":\"tcp_info_%s\",\"passed\":%s,\"request_bytes\":%d,\"tcp_info_calls\":%d,\"diagnostic\":\"%s\"}",
        unavailable?"unavailable":"available",good?"true":"false",total,tcp_info_calls,diagnostic);
    return good;
}
int main(int argc,char **argv) {
    WSADATA data; int standard, large,good=1; char send_error[384]="";
    if(WSAStartup(MAKEWORD(2,2),&data)) return 1;
    if(argc==2 && !strcmp(argv[1],"--socket-policy")) {
        printf("{\"peer\":\"127.0.0.1\",\"hardware_accessed\":false,\"cases\":[");
        good &= socket_policy_case("nodelay_before_sdk_init",0); printf(",");
        good &= socket_policy_case("nodelay_set_failure",1); printf(",");
        good &= socket_policy_case("nodelay_get_failure",2); printf(",");
        good &= socket_policy_case("nodelay_wrong_readback",3); printf(",");
        good &= rollover_case(); printf(",");
        request_id_start=247; tcp_info_calls=0;
        good &= cancel_stop_case("retired_255_then_stop_0",32,0,1); printf(",");
        good &= tcp_info_calls==0; request_id_start=0;
        good &= cancel_stop_case("cancel_partial_then_stop",32,0,1); printf(",");
        good &= tcp_info_calls==0;
        good &= tcp_info_case(0); printf(",");
        good &= tcp_info_case(1);
        printf("]}\n"); WSACleanup(); return good?0:2;
    }
    standard=exercise(0); large=exercise(1);
    good &= send_error_case(send_error,sizeof(send_error));
    printf("{\"peer\":\"127.0.0.1\",\"standard_bytes\":%d,\"multipart_bytes\":%d,\"hardware_accessed\":false,\"send_error\":\"%s\",\"cases\":[",standard,large,send_error);
#define CASE(name,large,split,initial,fragment,corrupt,closed,drip,expected) \
    good &= reply_case(name,large,split,initial,fragment,corrupt,closed,drip,expected,20,0,0,0)
#define LATE(name,large,split,corrupt,closed,timeout,before,selected,received,expected) \
    good &= reply_case(name,large,split,0,0,corrupt,closed,0,expected,timeout,before,selected,received)
    CASE("status_whole",0,0,0,0,0,0,0,PK_OK); printf(",");
    CASE("status_split_1_63",0,1,0,3000,0,0,0,PK_OK); printf(",");
    CASE("status_split_32_32",0,32,0,3000,0,0,0,PK_OK); printf(",");
    CASE("status_split_63_1",0,63,0,3000,0,0,0,PK_OK); printf(",");
    CASE("multipart_whole",1,0,0,0,0,0,0,PK_OK); printf(",");
    CASE("multipart_split",1,32,0,3000,0,0,0,PK_OK); printf(",");
    CASE("status_bad_id",0,32,0,3000,1,0,0,PK_ERR_TRANSFER); printf(",");
    CASE("status_bad_echo",0,0,0,0,3,0,0,PK_ERR_GENERIC); printf(",");
    CASE("multipart_bad_checksum",1,32,0,3000,2,0,0,PK_ERR_TRANSFER); printf(",");
    CASE("status_partial_close",0,32,0,0,0,1,0,PK_ERR_TRANSFER); printf(",");
    CASE("status_late_reply",0,0,35000,0,0,0,0,PK_ERR_TRANSFER); printf(",");
    CASE("status_whole_deadline",0,32,12000,12000,0,0,0,PK_ERR_TRANSFER); printf(",");
    CASE("multipart_slow_drip",1,0,0,5000,0,0,1,PK_ERR_TRANSFER); printf(",");
    LATE("idle_ready_late_full",0,0,0,0,100,0,110000,0,PK_OK); printf(",");
    LATE("idle_ready_late_partial",0,32,0,1,100,0,110000,0,PK_ERR_TRANSFER); printf(",");
    LATE("idle_ready_over_age",0,0,0,0,100,0,160000,0,PK_ERR_TRANSFER); printf(",");
    LATE("idle_whole_age_includes_send",0,0,0,0,100,70000,90000,0,PK_ERR_TRANSFER); printf(",");
    LATE("idle_recv_late_full",0,0,0,0,100,0,0,110000,PK_OK); printf(",");
    LATE("idle_recv_over_age",0,0,0,0,100,0,0,160000,PK_ERR_TRANSFER); printf(",");
    LATE("idle_ready_bad_checksum",0,0,2,0,100,0,110000,0,PK_ERR_TRANSFER); printf(",");
    LATE("idle_ready_bad_id",0,0,1,0,100,0,110000,0,PK_ERR_TRANSFER); printf(",");
    LATE("idle_ready_bad_echo",0,0,3,0,100,0,110000,0,PK_ERR_GENERIC); printf(",");
    LATE("motion_status_ready_late",0,0,0,0,20,0,30000,0,PK_ERR_TRANSFER); printf(",");
    LATE("multipart_ready_late",1,0,0,0,100,0,110000,0,PK_ERR_TRANSFER); printf(",");
    good &= reply_case("idle_fragments_keep_deadline",0,32,60000,60000,0,0,0,PK_ERR_TRANSFER,100,0,0,0); printf(",");
    good &= early_select_case("status_early_select_zero",0,0); printf(",");
    good &= early_select_case("multipart_early_select_zero",1,0); printf(",");
    good &= early_select_case("status_early_zero_deadline",0,1); printf(",");
    good &= early_select_case("multipart_early_zero_deadline",1,1); printf(",");
    motion_ready_budget_us=50000;
    CASE("multipart_wait_after_20ms",1,0,30000,0,0,0,0,PK_OK); printf(",");
    CASE("multipart_late_fragments",1,32,24000,6000,0,0,0,PK_OK); printf(",");
    CASE("multipart_absolute_limit",1,0,60000,0,0,0,0,PK_ERR_TRANSFER); printf(",");
    LATE("multipart_bounded_ready",1,0,0,0,20,0,25000,0,PK_OK); printf(",");
    LATE("multipart_bounded_recv",1,0,0,0,20,0,0,25000,PK_OK); printf(",");
    LATE("multipart_bounded_partial",1,32,0,1,20,0,25000,0,PK_ERR_TRANSFER); printf(",");
    LATE("multipart_bounded_bad_id",1,0,1,0,20,0,25000,0,PK_ERR_TRANSFER); printf(",");
    LATE("multipart_bounded_bad_checksum",1,0,2,0,20,0,25000,0,PK_ERR_TRANSFER); printf(",");
    LATE("multipart_bounded_over_age",1,0,0,0,20,0,60000,0,PK_ERR_TRANSFER); printf(",");
    LATE("multipart_bounded_recv_over_age",1,0,0,0,20,0,0,60000,PK_ERR_TRANSFER); printf(",");
    LATE("status_cannot_borrow_motion_budget",0,0,0,0,20,0,25000,0,PK_ERR_TRANSFER); printf(",");
    good &= early_select_case("multipart_bounded_early_zero_deadline",1,1); printf(",");
    motion_ready_budget_us=0;
    LATE("multipart_no_budget_late",1,0,0,0,20,0,25000,0,PK_ERR_TRANSFER);
    printf(","); good &= cancel_stop_case("cancel_empty_then_stop",0,0,1);
    printf(","); good &= cancel_stop_case("cancel_partial_then_stop",32,0,1);
    printf(","); good &= cancel_stop_case("cancel_unknown_id_rejected",32,1,1);
    printf(","); good &= cancel_stop_case("timeout_partial_then_stop",32,0,0);
    printf(","); good &= cancel_stop_case("late_complete_then_stop",64,0,0);
    printf(","); good &= send_guard_case("cancel_before_transmit",0);
    printf(","); good &= send_guard_case("partial_send_poisoned",17);
    printf("]}\n"); WSACleanup();
    return standard==64 && large==512 && good?0:2;
}
