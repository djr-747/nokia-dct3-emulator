#define _POSIX_C_SOURCE 200809L

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into content-mismatch failures.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *mo_tch_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/mo-tch-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/mo-tch-XXXXXX",
                     fixed_dirs[i]) < (int)sizeof path)
            fd = mkstemp(path);
    }
    if (fd < 0)
        return NULL;
    if (unlink(path) != 0) {
        close(fd);
        return NULL;
    }
    {
        FILE *f = fdopen(fd, "w+");
        if (!f)
            close(fd);
        return f;
    }
}

#include "gsm/radio/radio_ports.h"

/* Keep this focused observer test independent of the BTS implementation. */
const char *rf_ua_result_name(unsigned reason)
{
    return reason == RF_UA_RES_ACCEPTED ? "accepted" : "invalid";
}

static void capture_diag(const CobbaRfTxTargetUaDecision *decision,
                         char *out, size_t out_size)
{
    FILE *tmp = mo_tch_tmpfile();
    int saved = dup(STDERR_FILENO);
    size_t n;

    assert(tmp != NULL);
    assert(saved >= 0);
    fflush(stderr);
    assert(dup2(fileno(tmp), STDERR_FILENO) >= 0);
    rf_tx_trace_target_ua_decision(decision);
    fflush(stderr);
    assert(fseek(tmp, 0, SEEK_SET) == 0);
    n = fread(out, 1, out_size - 1u, tmp);
    out[n] = '\0';
    assert(dup2(saved, STDERR_FILENO) >= 0);
    close(saved);
    fclose(tmp);
}

int main(void)
{
    static const char expected[] =
        "[motch-ua] fn=17 kind=2 sapi=0 sabm_ok=1 rx_ok=0 ua=0 "
        "reason=accepted tgt_gen=33 arfcn=512 tn=3 tsc=4 cfg_epoch=9 "
        "src_seq=123456 l2=012AFF\n";
    CobbaRfTxTargetUaDecision decision = {
        .block_fn = 17u,
        .kind = 2u,
        .sapi = 0u,
        .sabm_ok = 1,
        .receiver_ok = 0,
        .ua_queued = 0,
        .target_generation = 33u,
        .arfcn = 512u,
        .tn = 3u,
        .tsc = 4u,
        .cfg_epoch = 9u,
        .source_seq = 123456u,
        .ua_result_reason = RF_UA_RES_ACCEPTED,
        .l2 = { 0x01u, 0x2Au, 0xFFu },
    };
    char output[256];

    unsetenv("MO_TCH_DIAG");
    capture_diag(&decision, output, sizeof output);
    assert(output[0] == '\0');

    /* getenv() presence is the historical gate: an empty value is still on. */
    setenv("MO_TCH_DIAG", "", 1);
    capture_diag(&decision, output, sizeof output);
    assert(strcmp(output, expected) == 0);

    setenv("MO_TCH_DIAG", "1", 1);
    capture_diag(&decision, output, sizeof output);
    assert(strcmp(output, expected) == 0);
    unsetenv("MO_TCH_DIAG");
    return 0;
}
