/* Test-only ordered UDP delay/jitter proxy, owned by the relay test thread.
 * All storage is fixed and every queue overflow fails the fixture. */
#ifndef LINK_TEST_DELAY_PROXY_H
#define LINK_TEST_DELAY_PROXY_H
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

enum { DELAY_PACKET_CAPACITY=256, DELAY_PACKET_BYTES=2048 };
typedef struct DelayPacket {
    uint64_t due;
    size_t length;
    struct sockaddr_in destination;
    uint8_t bytes[DELAY_PACKET_BYTES];
} DelayPacket;
typedef struct DelayQueue {
    DelayPacket packets[DELAY_PACKET_CAPACITY];
    unsigned read,write;
    uint64_t last_due;
} DelayQueue;
typedef struct DelayProxy {
    int front,back,have_client;
    struct sockaddr_in client,server;
    unsigned one_way_ms,jitter_ms,received;
    DelayQueue toward_server,toward_client;
} DelayProxy;
static int delay_socket(void)
{
    int fd=socket(AF_INET,SOCK_DGRAM,0);assert(fd>=0);
    struct sockaddr_in address;memset(&address,0,sizeof address);
    address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    assert(!bind(fd,(struct sockaddr *)&address,sizeof address));
    int flags=fcntl(fd,F_GETFL,0);assert(flags>=0 && !fcntl(fd,F_SETFL,flags|O_NONBLOCK));
    return fd;
}
static uint16_t delay_proxy_port(DelayProxy *proxy)
{
    struct sockaddr_in address;socklen_t size=sizeof address;
    assert(!getsockname(proxy->front,(struct sockaddr *)&address,&size));
    return ntohs(address.sin_port);
}
static void delay_proxy_open(DelayProxy *proxy,uint16_t server,unsigned delay,unsigned jitter)
{
    memset(proxy,0,sizeof *proxy);
    proxy->front=delay_socket();proxy->back=delay_socket();
    proxy->server.sin_family=AF_INET;
    proxy->server.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    proxy->server.sin_port=htons(server);
    proxy->one_way_ms=delay;proxy->jitter_ms=jitter;
}
static void delay_receive(DelayProxy *proxy,int fd,int from_client,uint64_t now)
{
    DelayQueue *queue=from_client?&proxy->toward_server:&proxy->toward_client;
    for(unsigned budget=0;budget<DELAY_PACKET_CAPACITY;++budget){
        uint8_t bytes[DELAY_PACKET_BYTES];struct sockaddr_in source;
        socklen_t size=sizeof source;
        ssize_t count=recvfrom(fd,bytes,sizeof bytes,0,(struct sockaddr *)&source,&size);
        if(count<0){
            if(errno==EINTR)continue;
            assert(errno==EAGAIN || errno==EWOULDBLOCK);break;
        }
        assert((size_t)count<sizeof bytes);
        if(from_client){proxy->client=source;proxy->have_client=1;}
        else assert(proxy->have_client && source.sin_port==proxy->server.sin_port);
        assert(queue->write-queue->read<DELAY_PACKET_CAPACITY);
        DelayPacket *packet=&queue->packets[queue->write++&(DELAY_PACKET_CAPACITY-1)];
        packet->length=(size_t)count;
        packet->destination=from_client?proxy->server:proxy->client;
        unsigned jitter=proxy->jitter_ms?proxy->received++%(proxy->jitter_ms+1):0;
        packet->due=now+proxy->one_way_ms+jitter;
        /* Keep packet order while modelling correlated arrival bursts. */
        if(packet->due<queue->last_due)packet->due=queue->last_due;
        queue->last_due=packet->due;
        memcpy(packet->bytes,bytes,(size_t)count);
    }
}
static void delay_send(DelayQueue *queue,int fd,uint64_t now)
{
    while(queue->read!=queue->write){
        DelayPacket *packet=&queue->packets[queue->read&(DELAY_PACKET_CAPACITY-1)];
        if(packet->due>now)break;
        ssize_t sent=sendto(fd,packet->bytes,packet->length,0,
            (struct sockaddr *)&packet->destination,sizeof packet->destination);
        if(sent<0){assert(errno==EAGAIN || errno==EWOULDBLOCK || errno==EINTR);break;}
        assert((size_t)sent==packet->length);++queue->read;
    }
}
static void delay_proxy_pump(DelayProxy *proxy,uint64_t now)
{
    delay_receive(proxy,proxy->front,1,now);delay_receive(proxy,proxy->back,0,now);
    delay_send(&proxy->toward_server,proxy->back,now);
    delay_send(&proxy->toward_client,proxy->front,now);
}
static void delay_proxy_close(DelayProxy *proxy)
{close(proxy->front);close(proxy->back);proxy->front=proxy->back=-1;}
#endif
