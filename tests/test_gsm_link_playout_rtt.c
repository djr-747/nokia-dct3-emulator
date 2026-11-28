#include "gsm/bts/gsm_link_endpoint.h"
#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <string.h>

static GsmLinkVoiceFrame voice(uint64_t seq,uint64_t timestamp)
{
    GsmLinkVoiceFrame f={0};f.seq=seq;f.media_ts=timestamp;
    f.kind=GSM_LINK_FRAME_SPEECH;f.codec[0]=0xd0u;return f;
}
static void initialize(GsmLinkEndpoint *ep,unsigned base)
{
    gsm_link_endpoint_init(ep);gsm_link_endpoint_set_enabled(ep,1);
    assert(gsm_link_endpoint_set_playout_delay(ep,base));
}
static void test_hint_is_value_only(void)
{
    GsmLinkEndpoint ep,copy;
    initialize(&ep,3);
    GsmLinkVoiceFrame f=voice(1,0),out;
    assert(gsm_link_dl_deliver(&ep,&f));
    assert(!gsm_link_dl_consume_frame(&ep,0,11,7,&out));
    memcpy(&copy,&ep,sizeof copy);
    gsm_link_dl_recommend_rtt(&ep,100);
    assert(__atomic_load_n(&ep.recommended_delay_groups,__ATOMIC_ACQUIRE)==8);
    copy.recommended_delay_groups=8;
    assert(!memcmp(&copy,&ep,sizeof ep));
    assert(ep.playout_delay_groups==3 && ep.sync.local_group0==3);
    const uint32_t rtt[]={0,1,10,11,30,45,80,200,UINT32_MAX};
    const unsigned expected[]={0,1,1,2,3,5,8,8,8};
    for(unsigned i=0;i<sizeof rtt/sizeof *rtt;++i){
        gsm_link_dl_recommend_rtt(&ep,rtt[i]);
        assert(__atomic_load_n(&ep.recommended_delay_groups,__ATOMIC_ACQUIRE)==expected[i]);
    }
    gsm_link_endpoint_reset(&ep);
    assert(ep.playout_delay_groups==3 && ep.playout_base_delay_groups==3);
    assert(!__atomic_load_n(&ep.recommended_delay_groups,__ATOMIC_ACQUIRE));
    initialize(&ep,0);gsm_link_dl_recommend_rtt(&ep,100);
    assert(gsm_link_dl_deliver(&ep,&f));
    assert(gsm_link_dl_consume_frame(&ep,0,11,7,&out) && out.seq==1);
    assert(!ep.playout_delay_groups);
}
static void stable_timeline(unsigned rtt,unsigned delay)
{
    GsmLinkEndpoint ep;GsmLinkVoiceFrame f,out;
    unsigned supplied=0,played=0,first_group=UINT32_MAX;
    const unsigned jitter[]={0,7,3,11,4};
    initialize(&ep,3);gsm_link_dl_recommend_rtt(&ep,rtt);
    unsigned travel=rtt/2;
    for(unsigned ms=0;ms<=180200u+travel;++ms){
        if(supplied<9000 && ms>=supplied*20u+travel+jitter[supplied%5]){
            f=voice(supplied+1,(uint64_t)supplied*160);
            assert(gsm_link_dl_deliver(&ep,&f));++supplied;
        }
        if(ms%20u==0 && gsm_link_dl_consume_frame(&ep,ms/20u,11,7,&out)){
            if(first_group==UINT32_MAX)first_group=ms/20u;
            assert(out.seq==++played && out.media_ts==(uint64_t)(played-1)*160);
        }
    }
    assert(first_group==(travel+19u)/20u+delay);
    assert(supplied==9000 && played==supplied);
    assert(!gsm_link_dl_stale(&ep) && !gsm_link_dl_dropped(&ep));
    assert(ep.playout_delay_groups==delay);
}
static void test_growing_delay_preserves_speech(void)
{
    GsmLinkEndpoint ep;GsmLinkVoiceFrame out;
    unsigned played=0,previous=1;
    initialize(&ep,3);gsm_link_dl_recommend_rtt(&ep,10);
    for(unsigned group=0;group<2408;++group){
        if(group==100)gsm_link_dl_recommend_rtt(&ep,100);
        if(group<2400){GsmLinkVoiceFrame f=voice(group+1,(uint64_t)group*160);assert(gsm_link_dl_deliver(&ep,&f));}
        if(gsm_link_dl_consume_frame(&ep,group,11,7,&out))assert(out.seq==++played);
        if(group<100)assert(ep.playout_delay_groups==1);
        else{
            assert(ep.playout_delay_groups>=previous && ep.playout_delay_groups<=previous+1);
            previous=ep.playout_delay_groups;
        }
        assert(gsm_link_dl_depth(&ep)<=9);
    }
    assert(played==2400 && ep.playout_delay_groups==8);
    assert(!gsm_link_dl_stale(&ep) && !gsm_link_dl_dropped(&ep));
}
static void test_lower_delay_waits_for_gaps(void)
{
    GsmLinkEndpoint ep;GsmLinkVoiceFrame out;
    unsigned supplied=0,played=0;
    initialize(&ep,3);gsm_link_dl_recommend_rtt(&ep,100);
    for(unsigned group=0;group<1609;++group){
        if(group==20)gsm_link_dl_recommend_rtt(&ep,10);
        if(group<1600 && group%200<100){
            GsmLinkVoiceFrame f=voice(++supplied,(uint64_t)group*160);
            assert(gsm_link_dl_deliver(&ep,&f));
        }
        if(gsm_link_dl_consume_frame(&ep,group,11,7,&out)){
            assert(out.seq==++played);
            unsigned source=((played-1)/100)*200+(played-1)%100;
            assert(out.media_ts==(uint64_t)source*160);
        }
        /* No speech is dropped to reduce delay during an uninterrupted run. */
        if(group>20 && group<100)assert(ep.playout_delay_groups==8);
    }
    assert(supplied==800 && played==supplied && ep.playout_delay_groups==1);
    assert(!gsm_link_dl_stale(&ep) && !gsm_link_dl_dropped(&ep));
}
static void test_clock_recovery_restarts_adjustment_cooldown(void)
{
    GsmLinkEndpoint ep;GsmLinkVoiceFrame out,f=voice(1,0);
    initialize(&ep,3);gsm_link_dl_recommend_rtt(&ep,10);
    assert(gsm_link_dl_deliver(&ep,&f));
    assert(!gsm_link_dl_consume_frame(&ep,1000,11,7,&out));
    assert(gsm_link_dl_consume_frame(&ep,1001,11,7,&out));
    gsm_link_dl_recommend_rtt(&ep,100);
    for(unsigned i=0;i<16;++i){
        f=voice(i+2,(uint64_t)(100+i)*160);assert(gsm_link_dl_deliver(&ep,&f));
    }
    assert(gsm_link_dl_consume_frame(&ep,0,11,7,&out) && out.seq==17);
    assert(gsm_link_dl_stale(&ep)==15);
    for(unsigned group=1;group<=12;++group){
        f=voice(17+group,(uint64_t)(115+group)*160);assert(gsm_link_dl_deliver(&ep,&f));
        (void)gsm_link_dl_consume_frame(&ep,group,11,7,&out);
    }
    /* A timer from the old clock must not prevent the current hint from
     * taking effect after the normal200ms cooldown on the new clock. */
    assert(ep.playout_delay_groups>=2);
}
static void test_sparse_future_packets_keep_their_timestamps(void)
{
    for(unsigned kind=GSM_LINK_FRAME_SPEECH;kind<=GSM_LINK_FRAME_SID;++kind){
        GsmLinkEndpoint ep;GsmLinkVoiceFrame out,f=voice(1,0);
        initialize(&ep,3);gsm_link_dl_recommend_rtt(&ep,10);
        assert(gsm_link_dl_deliver(&ep,&f));
        assert(!gsm_link_dl_consume_frame(&ep,0,11,7,&out));
        assert(gsm_link_dl_consume_frame(&ep,1,11,7,&out));
        f=voice(2,100u*160u);f.kind=(uint8_t)kind;assert(gsm_link_dl_deliver(&ep,&f));
        f=voice(3,(kind==GSM_LINK_FRAME_SPEECH?110u:101u)*160u);f.kind=(uint8_t)kind;
        assert(gsm_link_dl_deliver(&ep,&f));
        assert(!gsm_link_dl_consume_frame(&ep,2,11,7,&out));
        assert(ep.sync.sender_ts0==0 && ep.sync.local_group0==1);
    }
}
typedef struct HintRace {
    GsmLinkEndpoint *ep;
    int started,done;
    unsigned writes;
} HintRace;
static void *publish_rtts(void *context)
{
    HintRace *race=context;
    unsigned i=0;
    do{
        gsm_link_dl_recommend_rtt(race->ep,(i%3==0)?0:(i%3==1)?2:100);
        if(!i)__atomic_store_n(&race->started,1,__ATOMIC_RELEASE);
        ++i;
    }while(i<300000 || !__atomic_load_n(&race->done,__ATOMIC_ACQUIRE));
    race->writes=i;return NULL;
}
static void test_concurrent_hints_and_playout(void)
{
    GsmLinkEndpoint ep;GsmLinkVoiceFrame out;pthread_t writer;
    initialize(&ep,3);HintRace race={.ep=&ep};
    assert(!pthread_create(&writer,NULL,publish_rtts,&race));
    while(!__atomic_load_n(&race.started,__ATOMIC_ACQUIRE))sched_yield();
    unsigned played=0;
    for(unsigned group=0;group<12009;++group){
        if(group<12000){GsmLinkVoiceFrame f=voice(group+1,(uint64_t)group*160);assert(gsm_link_dl_deliver(&ep,&f));}
        if(gsm_link_dl_consume_frame(&ep,group,11,7,&out))assert(out.seq==++played);
        assert(ep.playout_delay_groups>=1 && ep.playout_delay_groups<=8);
    }
    __atomic_store_n(&race.done,1,__ATOMIC_RELEASE);
    assert(!pthread_join(writer,NULL) && race.writes>=300000);
    assert(played==12000 && !gsm_link_dl_stale(&ep) && !gsm_link_dl_dropped(&ep));
}
int main(void)
{
    test_hint_is_value_only();
    stable_timeline(0,3);stable_timeline(1,1);stable_timeline(11,2);
    stable_timeline(30,3);stable_timeline(45,5);stable_timeline(80,8);stable_timeline(200,8);
    test_growing_delay_preserves_speech();test_lower_delay_waits_for_gaps();
    test_clock_recovery_restarts_adjustment_cooldown();
    test_sparse_future_packets_keep_their_timestamps();
    test_concurrent_hints_and_playout();
    puts("RTT playout: startup, 3-minute jitter, growth, gap-only reduction and atomic hints PASS");
    return 0;
}
