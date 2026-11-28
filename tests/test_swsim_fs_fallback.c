/* SWSIM staging-path fallback: SWSIM_FS_OUT wins, /tmp is the default while
 * writable, otherwise the workspace-local tmp/ fallback. */
#include "sim_swsim.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(void)
{
    assert(!strcmp(swsim_pick_fs_path("/srv/sim/stage.swiccfs", 1),
                   "/srv/sim/stage.swiccfs"));
    assert(!strcmp(swsim_pick_fs_path("/srv/sim/stage.swiccfs", 0),
                   "/srv/sim/stage.swiccfs"));
    assert(!strcmp(swsim_pick_fs_path(NULL, 1),
                   "/tmp/dct3_swsim.swiccfs"));
    assert(!strcmp(swsim_pick_fs_path("", 1),
                   "/tmp/dct3_swsim.swiccfs"));
    assert(!strcmp(swsim_pick_fs_path(NULL, 0),
                   "tmp/dct3_swsim.swiccfs"));

    setenv("SWSIM_FS_OUT", "tmp/test-fallback-stage.swiccfs", 1);
    unsetenv("SWSIM_FS_PATH");
    swsim_fs_path_reset();
    assert(!strcmp(swsim_fs_path(), "tmp/test-fallback-stage.swiccfs"));

    /* The compatibility name is lower priority than the established OUT
     * override, but works when OUT is absent. */
    unsetenv("SWSIM_FS_OUT");
    setenv("SWSIM_FS_PATH", "tmp/test-path-stage.swiccfs", 1);
    swsim_fs_path_reset();
    assert(!strcmp(swsim_fs_path(), "tmp/test-path-stage.swiccfs"));

    unsetenv("SWSIM_FS_PATH");
    swsim_fs_path_reset();
    {
        const char *first = swsim_fs_path();
        char probe[300];
        FILE *w;

        assert(first && *first);
        assert(swsim_fs_path() == first);
        assert(!strcmp(first, "/tmp/dct3_swsim.swiccfs") ||
               !strcmp(first, "tmp/dct3_swsim.swiccfs"));
        snprintf(probe, sizeof probe, "%s.wtest", first);
        w = fopen(probe, "wb");
        assert(w);
        assert(fputc(0, w) == 0);
        assert(fclose(w) == 0);
        assert(remove(probe) == 0);
    }

    swsim_fs_path_reset();
    unsetenv("SWSIM_FS_OUT");
    unsetenv("SWSIM_FS_PATH");
    return 0;
}
