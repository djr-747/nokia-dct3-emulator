#include "net/gsm_link_storage.h"

#include <string.h>
#define JSMN_STATIC
#define JSMN_STRICT
#include "jsmn.h"

static int skip_value(const jsmntok_t *tokens, int count, int i)
{
    int end = tokens[i].end;
    for (++i; i < count && tokens[i].start < end; ++i) {}
    return i;
}

static int start(const jsmntok_t *token)
{
    return token->start - (token->type == JSMN_STRING);
}

static int finish(const jsmntok_t *token)
{
    return token->end + (token->type == JSMN_STRING);
}

static int whitespace(const char *json, int from, int to)
{
    if (from > to) return 0;
    for (; from < to; ++from)
        if (json[from] != ' ' && json[from] != '\n' && json[from] != '\r' && json[from] != '\t') return 0;
    return 1;
}

static int primitive(const char *json, const jsmntok_t *token)
{
    const char *p = json + token->start;
    int n = token->end - token->start, i = 0;
    if ((n == 4 && (!memcmp(p,"true",4u) || !memcmp(p,"null",4u))) ||
        (n == 5 && !memcmp(p,"false",5u))) return 1;
    if (n && p[0] == '-') ++i;
    if (i >= n || (p[i] == '0' && i + 1 != n)) return 0;
    for (; i < n; ++i) if (p[i] < '0' || p[i] > '9') return 0;
    return 1;
}

/* jsmn tokenizes; explicitly check separators, integer syntax, nested
 * duplicate keys and depth instead of treating tokenization as validation. */
static int structure(const char *json, const jsmntok_t *tokens, int count, int at, unsigned depth)
{
    int end = skip_value(tokens,count,at), i = at + 1, pos = tokens[at].start + 1;
    int object = tokens[at].type == JSMN_OBJECT;
    if (depth > 8u) return 0;
    if (tokens[at].type == JSMN_STRING)
        return json[tokens[at].start-1] == '"' && json[tokens[at].end] == '"';
    if (tokens[at].type == JSMN_PRIMITIVE) return primitive(json,&tokens[at]);
    if (!object && tokens[at].type != JSMN_ARRAY) return 0;
    while (i < end) {
        int value = i;
        if (!whitespace(json,pos,start(&tokens[i]))) return 0;
        if (object) {
            int colon, prior;
            if (tokens[i].type != JSMN_STRING || i + 1 >= end) return 0;
            for (prior = at + 1; prior < i; prior = skip_value(tokens,count,prior + 1)) {
                int n = tokens[i].end - tokens[i].start;
                if (n == tokens[prior].end - tokens[prior].start &&
                    !memcmp(json + tokens[i].start,json + tokens[prior].start,(size_t)n)) return 0;
            }
            colon = finish(&tokens[i]);
            while (colon < start(&tokens[i+1]) && whitespace(json,colon,colon+1)) ++colon;
            if (json[colon] != ':' || !whitespace(json,colon+1,start(&tokens[i+1]))) return 0;
            value = i + 1;
        }
        if (!structure(json,tokens,count,value,depth+1u)) return 0;
        pos = finish(&tokens[value]);
        i = skip_value(tokens,count,value);
        if (i < end) {
            while (pos < tokens[at].end - 1 && whitespace(json,pos,pos+1)) ++pos;
            if (json[pos++] != ',') return 0;
        }
    }
    return whitespace(json,pos,tokens[at].end-1);
}

static int parse(const char *json, unsigned len, jsmntok_t *tokens, unsigned cap, unsigned root_type)
{
    jsmn_parser parser;
    int count;
    unsigned first = 0u, last = len;
    if (!json || !len || len > GSM_LINK_STORAGE_RECORD_MAX) return -1;
    for (unsigned j = 0; j < len; ++j) {
        unsigned char ch = (unsigned char)json[j];
        if (ch == '\\' || ch >= 127u ||
            (ch < 32u && ch != '\n' && ch != '\r' && ch != '\t')) return -1;
    }
    while (first < len && (json[first] == ' ' || json[first] == '\n' ||
            json[first] == '\r' || json[first] == '\t')) ++first;
    while (last > first && (json[last-1u] == ' ' || json[last-1u] == '\n' ||
            json[last-1u] == '\r' || json[last-1u] == '\t')) --last;
    jsmn_init(&parser);
    count = jsmn_parse(&parser, json, len, tokens, cap);
    if (count < 1 || (unsigned)tokens[0].type != root_type ||
        tokens[0].start != (int)first || tokens[0].end != (int)last) return -1;
    if (!structure(json,tokens,count,0,0u)) return -1;
    return count;
}

int gsm_link_storage_json_valid(const char *json, unsigned len)
{
    jsmntok_t tokens[256];
    return parse(json, len, tokens, 256u, JSMN_OBJECT) > 0;
}

int gsm_link_storage_json_get(const char *json, unsigned len, const char *key,
    char *value, unsigned capacity, unsigned *type)
{
    jsmntok_t tokens[256];
    int count = parse(json, len, tokens, 256u, JSMN_OBJECT), i;
    size_t key_len;
    if (count < 1 || !key || !value || !capacity) return -1;
    key_len = strlen(key);
    for (i = 1; i < count;) {
        int v = i + 1;
        if ((size_t)(tokens[i].end - tokens[i].start) == key_len &&
            !memcmp(json + tokens[i].start, key, key_len)) {
            unsigned n = (unsigned)(tokens[v].end - tokens[v].start);
            if (n >= capacity) return -1;
            memcpy(value, json + tokens[v].start, n);
            value[n] = 0;
            if (type) *type = (unsigned)tokens[v].type;
            return 1;
        }
        i = skip_value(tokens, count, v);
    }
    return 0;
}

int gsm_link_storage_json_item(const char *json, unsigned len, unsigned index,
    char *value, unsigned capacity, unsigned *type)
{
    jsmntok_t tokens[256];
    int count = parse(json,len,tokens,256u,JSMN_ARRAY), i = 1;
    if (count < 1 || !value || !capacity) return -1;
    for (unsigned at = 0; i < count; ++at) {
        if (at == index) {
            unsigned n = (unsigned)(tokens[i].end - tokens[i].start);
            if (n >= capacity) return -1;
            memcpy(value,json+tokens[i].start,n); value[n]=0;
            if (type) *type=(unsigned)tokens[i].type;
            return 1;
        }
        i=skip_value(tokens,count,i);
    }
    return 0;
}
