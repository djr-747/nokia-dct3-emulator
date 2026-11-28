#define _GNU_SOURCE
#include "net/gsm_link_storage.h"

#include <assert.h>
#include <dirent.h>
#include <inttypes.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static uint64_t millis(void)
{
    struct timespec now;
    assert(!clock_gettime(CLOCK_MONOTONIC, &now));
    return (uint64_t)now.tv_sec * 1000u + (uint64_t)now.tv_nsec / 1000000u;
}

static void poll_until_ready(GsmLinkStorage *s)
{
    uint64_t until = millis() + 5000u;
    while (!s->ready && !s->failed && millis() < until) {
        gsm_link_storage_poll(s); usleep(1000u);
    }
    assert(s->ready && !s->failed);
}

static void field(const char *json, const char *key, char *out, unsigned cap)
{
    assert(gsm_link_storage_json_get(json, (unsigned)strlen(json), key, out, cap, NULL) == 1);
}

static void exchange(GsmLinkStorage *s, const char *method, const char *args,
                       char *result, unsigned capacity)
{
    GsmLinkStorageReply reply;
    uint64_t id, until = millis() + 5000u;
    char ok[8];
    assert(gsm_link_storage_request(s, method, args, (unsigned)strlen(args), &id) == 1);
    while (!gsm_link_storage_take(s, &reply)) {
        assert(millis() < until);
        gsm_link_storage_poll(s); usleep(1000u);
    }
    assert(reply.id == id);
    field(reply.json, "ok", ok, sizeof ok);
    assert(!strcmp(ok, "true"));
    field(reply.json, "result", result, capacity);
}

static void json_checks(void)
{
    char value[64]; unsigned type;
    const char good[] = "{\"v\":1,\"items\":[{\"id\":\"1\"}],\"end\":true}";
    assert(gsm_link_storage_json_valid(good, sizeof good - 1u));
    assert(gsm_link_storage_json_get(good,sizeof good-1u,"items",value,sizeof value,&type) == 1);
    assert(type == GSM_LINK_STORAGE_ARRAY && !strcmp(value,"[{\"id\":\"1\"}]"));
    assert(gsm_link_storage_json_get(good,sizeof good-1u,"end",value,sizeof value,&type) == 1);
    assert(type == GSM_LINK_STORAGE_PRIMITIVE && !strcmp(value,"true"));
    assert(gsm_link_storage_json_get(good,sizeof good-1u,"absent",value,sizeof value,&type) == 0);
    assert(!gsm_link_storage_json_valid("{\"id\":1,\"id\":2}", 15u));
    assert(!gsm_link_storage_json_valid("{}{}", 4u));
    assert(!gsm_link_storage_json_valid("{\"id\":\"\\u0031\"}", 15u));
    assert(!gsm_link_storage_json_valid("[]", 2u));
    {
        const char *bad[] = {"{\"a\" 1}","{\"a\":1 \"b\":2}","{\"a\":1,}",
            "{\"a\":truejunk}","{\"a\":[1 2]}","{\"a\":{\"x\":1,\"x\":2}}",
            "{\"a\":01}","{\"a\":-}","{\"a\":1.5}"};
        for (unsigned i=0;i<sizeof bad/sizeof bad[0];++i)
            assert(!gsm_link_storage_json_valid(bad[i],(unsigned)strlen(bad[i])));
        assert(gsm_link_storage_json_item("[{\"id\":1},true]",15u,0u,value,sizeof value,&type)==1);
        assert(type==GSM_LINK_STORAGE_OBJECT && !strcmp(value,"{\"id\":1}"));
    }
}

static void database_roundtrip(const char *directory)
{
    GsmLinkStorage s = {0};
    GsmLinkStorageConfig cfg = {0};
    char database[512], result[4097], operation[40], args[512], state[40];
    snprintf(database, sizeof database, "%s/client.sqlite", directory);
    cfg.worker_path = "tools/gsm_link_storage_worker.py";
    cfg.database_path = database; cfg.client = 1; cfg.device_id = "device-a";
    assert(!gsm_link_storage_start(&s, &cfg));
    assert(gsm_link_storage_start(&s, &cfg) == -1);
    poll_until_ready(&s);
    exchange(&s, "mo_prepare", "{\"local_id\":\"00000000000000000000000000000001\",\"tpdu_base64\":\"YQ==\"}", result, sizeof result);
    field(result, "op_id", operation, sizeof operation);
    assert(strlen(operation) == 32u);
    snprintf(args, sizeof args, "{\"op_id\":\"%s\",\"outcome\":\"accepted\"}", operation);
    exchange(&s, "mo_result", args, result, sizeof result);
    field(result,"state",state,sizeof state); assert(!strcmp(state,"accepted"));
    gsm_link_storage_stop(&s);
    assert(!s.started && !s.child);
    assert(!gsm_link_storage_start(&s, &cfg)); poll_until_ready(&s);
    exchange(&s,"mo_prepare","{\"local_id\":\"00000000000000000000000000000001\",\"tpdu_base64\":\"YQ==\"}",result,sizeof result);
    field(result,"op_id",state,sizeof state); assert(!strcmp(state,operation));
    field(result,"state",state,sizeof state); assert(!strcmp(state,"accepted"));
    gsm_link_storage_stop(&s);
    puts("storage: real SQLite client result survives native-owner restart");
}

static void stalled_worker(const char *directory)
{
    GsmLinkStorage s = {0};
    GsmLinkStorageConfig cfg = {0};
    GsmLinkStorageReply reply;
    char script[512], database[512];
    FILE *out;
    uint64_t ids[GSM_LINK_STORAGE_CREDITS], unchanged = 991u, begin;
    snprintf(script,sizeof script,"%s/stalled.py",directory);
    snprintf(database,sizeof database,"%s/stalled.sqlite",directory);
    out = fopen(script,"w"); assert(out);
    assert(fputs("import sys,struct,time,json\nb=json.dumps(dict(v=1,id='0',ok=True,schema=1,mode='relay')).encode()\nsys.stdout.buffer.write(struct.pack('!I',len(b))+b);sys.stdout.buffer.flush()\ntime.sleep(60)\n",out) >= 0);
    assert(!fclose(out));
    cfg.worker_path=script; cfg.database_path=database;
    assert(!gsm_link_storage_start(&s,&cfg)); poll_until_ready(&s);
    for (unsigned i=0;i<GSM_LINK_STORAGE_CREDITS;++i)
        assert(gsm_link_storage_request(&s,"maintain","{}",2u,&ids[i]) == 1);
    assert(gsm_link_storage_request(&s,"maintain","{}",2u,&unchanged) == 0);
    assert(unchanged == 991u);
    begin=millis();
    for (unsigned i=0;i<100u;++i) gsm_link_storage_poll(&s);
    assert(millis()-begin < 500u); /* Child stalls for 60 s; owner never waits. */
    assert(!gsm_link_storage_take(&s,&reply));
    assert(!kill(s.child,SIGKILL));
    begin=millis();
    while (!s.failed && millis()-begin<5000u) { gsm_link_storage_poll(&s); usleep(1000u); }
    assert(s.failed);
    for (unsigned i=0;i<GSM_LINK_STORAGE_CREDITS;++i) {
        char ok[8], code[32];
        assert(gsm_link_storage_take(&s,&reply) && reply.id==ids[i]);
        field(reply.json,"ok",ok,sizeof ok); field(reply.json,"code",code,sizeof code);
        assert(!strcmp(ok,"false") && !strcmp(code,"temporary-failure"));
    }
    assert(!gsm_link_storage_take(&s,&reply));
    gsm_link_storage_stop(&s);
    puts("storage: bounded credits, nonblocking stalled worker, retained failure replies");
}

static void cleanup(const char *directory)
{
    DIR *dir=opendir(directory); struct dirent *entry; char path[1024];
    assert(dir);
    while ((entry=readdir(dir))) {
        if (!strcmp(entry->d_name,".") || !strcmp(entry->d_name,"..")) continue;
        snprintf(path,sizeof path,"%s/%s",directory,entry->d_name);
        assert(!unlink(path));
    }
    assert(!closedir(dir)); assert(!rmdir(directory));
}

static void uncorrelated_reply(const char *directory)
{
    GsmLinkStorage s={0}; GsmLinkStorageConfig cfg={0}; GsmLinkStorageReply reply;
    char script[512], database[512], ok[8];
    uint64_t id, until;
    FILE *file;
    snprintf(script,sizeof script,"%s/wrong-id.py",directory);
    snprintf(database,sizeof database,"%s/wrong-id.sqlite",directory);
    file=fopen(script,"w"); assert(file);
    assert(fputs("import sys,struct,json,time\ndef send(m):\n b=json.dumps(m).encode();sys.stdout.buffer.write(struct.pack('!I',len(b))+b);sys.stdout.buffer.flush()\nsend(dict(v=1,id='0',ok=True,schema=1,mode='relay'))\nn=struct.unpack('!I',sys.stdin.buffer.read(4))[0];sys.stdin.buffer.read(n)\nsend(dict(v=1,id='999',ok=True,result=dict(state='accepted')))\ntime.sleep(60)\n",file)>=0);
    assert(!fclose(file));
    cfg.worker_path=script;cfg.database_path=database;
    assert(!gsm_link_storage_start(&s,&cfg));poll_until_ready(&s);
    assert(gsm_link_storage_request(&s,"maintain","{}",2u,&id)==1);
    until=millis()+5000u;
    while (!s.failed && millis()<until) { gsm_link_storage_poll(&s);usleep(1000u); }
    assert(s.failed && gsm_link_storage_take(&s,&reply) && reply.id==id);
    field(reply.json,"ok",ok,sizeof ok);assert(!strcmp(ok,"false"));
    gsm_link_storage_stop(&s);
    puts("storage: uncorrelated success cannot complete another operation");
}

int main(void)
{
    char directory[]="build/link-storage-test.XXXXXX";
    assert(mkdtemp(directory));
    json_checks(); database_roundtrip(directory); stalled_worker(directory);
    uncorrelated_reply(directory); cleanup(directory);
    puts("gsm link storage: PASS");
    return 0;
}
