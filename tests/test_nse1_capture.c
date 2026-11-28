#include <assert.h>
#include <string.h>
#include <stdio.h>
#include "harness/nse1_capture.h"
static Nse1Ingress mk(void){Nse1Ingress x;unsigned i;memset(&x,0,sizeof x);x.source.source_seq=9;x.source.source_id=2;x.source.provenance=3;x.tuple.assignment_generation=1;x.tuple.config_epoch=2;x.tuple.native_config_epoch=3;x.tuple.arfcn=100;x.tuple.bsic=4;x.tuple.channel_type=8;x.tuple.tn=1;x.tuple.tsc=2;x.window.block_fn=1000;for(i=0;i<4;i++){x.window.burst[i].fn=1000+i;x.window.burst[i].air_qs=(uint8_t)(1+i);x.window.burst[i].hash_alg=1;x.window.burst[i].hash_len=1;x.window.burst[i].hash[0]=(uint8_t)(i+1);}for(i=0;i<23;i++)x.l2[i]=(uint8_t)i;return x;}
static NativeD2mReport dr(int d){NativeD2mReport r;memset(&r,0,sizeof r);r.sequence=55;r.head_advanced=(uint8_t)d;r.head_before=10;r.head_after=(uint16_t)(d?11:10);r.len=2;r.body[0]=0xa5;r.body[1]=0x5a;r.assignment_valid=r.config_valid=r.native_config_valid=1;r.arfcn_valid=r.bsic_valid=r.channel_type_valid=r.tn_valid=r.subslot_valid=r.tsc_valid=1;r.assignment_generation=1;r.config_epoch=2;r.native_config_epoch=3;r.arfcn=100;r.bsic=4;r.channel_type=8;r.tn=1;r.tsc=2;r.fn=1000;r.fn_valid=1;return r;}
static void ack_ok(Nse1CaptureLedger *l, const Nse1Tuple *t){Nse1Ack a;memset(&a,0,sizeof a);a.native_sequence=55;a.source_id=2;a.provenance=3;a.config_epoch=2;a.native_config_epoch=3;a.tuple=*t;a.len=1;assert(nse1_capture_ack(l,&a));}
static void drained(Nse1CaptureLedger *l, Nse1Tuple *t){Nse1Ingress x=mk();NativeD2mReport r=dr(0);Nse1CaptureSnapshot s;nse1_capture_reset(l);assert(nse1_capture_ingress(l,&x));assert(nse1_capture_observe_d2m(l,&r));r=dr(1);assert(nse1_capture_observe_d2m(l,&r));assert(nse1_capture_snapshot(l,&s));*t=s.ingress.tuple;}
int main(void){Nse1CaptureLedger l;Nse1Ingress x=mk();NativeD2mReport r;Nse1CaptureSnapshot s;Nse1Tuple tuple;
 nse1_capture_reset(&l); assert(nse1_capture_ingress(&l,&x)); x.l2[0]=99; assert(nse1_capture_snapshot(&l,&s)&&s.ingress.l2[0]==0); tuple=s.ingress.tuple;
 r=dr(0); assert(nse1_capture_observe_d2m(&l,&r)); assert(!nse1_capture_ack(&l,NULL));
 { NativeD2mReport dup=r; dup.body[0]^=1; assert(!nse1_capture_observe_d2m(&l,&dup)); assert(nse1_capture_status(&l).state==NSE1_INVALID); }
 nse1_capture_reset(&l); x=mk(); assert(nse1_capture_ingress(&l,&x)); r=dr(0); assert(nse1_capture_observe_d2m(&l,&r)); assert(!nse1_capture_observe_d2m(&l,&r));
 nse1_capture_reset(&l); x=mk(); assert(nse1_capture_ingress(&l,&x)); r=dr(0); assert(nse1_capture_observe_d2m(&l,&r)); r=dr(1); assert(nse1_capture_observe_d2m(&l,&r)); ack_ok(&l,&tuple); assert(nse1_capture_status(&l).state==NSE1_COMPLETE);
 nse1_capture_reset(&l); x=mk(); x.window.burst[2].fn++; assert(!nse1_capture_ingress(&l,&x));
 nse1_capture_reset(&l); x=mk(); x.window.burst[1].air_qs=9; assert(!nse1_capture_ingress(&l,&x));
 nse1_capture_reset(&l); x=mk(); x.window.burst[0].hash[0]=0; assert(!nse1_capture_ingress(&l,&x));
 nse1_capture_reset(&l); x=mk(); assert(nse1_capture_ingress(&l,&x)); r=dr(2); assert(!nse1_capture_observe_d2m(&l,&r));
 nse1_capture_reset(&l); x=mk(); assert(nse1_capture_ingress(&l,&x)); r=dr(1); assert(!nse1_capture_observe_d2m(&l,&r)); assert(nse1_capture_status(&l).state==NSE1_INVALID);
 { Nse1Ack a; drained(&l,&tuple); memset(&a,0,sizeof a); a.native_sequence=55;a.source_id=2;a.provenance=3;a.config_epoch=2;a.native_config_epoch=3;a.tuple=tuple;a.len=1;
   a.source_id=9; assert(!nse1_capture_ack(&l,&a));
   drained(&l,&tuple); a.source_id=2; a.provenance=9; assert(!nse1_capture_ack(&l,&a));
   drained(&l,&tuple); a.provenance=3; a.tuple.config_epoch=99; assert(!nse1_capture_ack(&l,&a));
   drained(&l,&tuple); a.tuple=tuple; a.native_sequence=56; assert(!nse1_capture_ack(&l,&a));
   drained(&l,&tuple); a.native_sequence=55; a.len=0; assert(!nse1_capture_ack(&l,&a)); }
 puts("nse1 capture ledger: PASS");return 0;}
